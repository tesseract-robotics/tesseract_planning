#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <tesseract/common/logging.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <boost/uuid/random_generator.hpp>

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/environment/environment.h>
#include <tesseract/environment/commands/replace_joint_command.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/wait_instruction.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>
#include <tesseract/time_parameterization/ruckig/cereal_serialization.h>
#include <tesseract/time_parameterization/ruckig/ruckig_trajectory_smoothing.h>
#include <tesseract/time_parameterization/ruckig/ruckig_trajectory_smoothing_profiles.h>
#include <tesseract/time_parameterization/isp/iterative_spline_parameterization.h>
#include <tesseract/time_parameterization/isp/iterative_spline_parameterization_profiles.h>

#include <ruckig/input_parameter.hpp>
#include <ruckig/ruckig.hpp>
#include <ruckig/trajectory.hpp>

using namespace tesseract::time_parameterization;
using namespace tesseract::command_language;

// Initialize one-joint, 3 points exactly the same.
CompositeInstruction createRepeatedPointTrajectory()
{
  const int num = 3;
  std::vector<tesseract::common::JointId> joint_ids = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"
  };

  CompositeInstruction program;
  for (int i = 0; i < num; i++)
  {
    StateWaypoint swp{ joint_ids, Eigen::VectorXd::Zero(6) };
    swp.getPosition()[0] = 1;
    program.push_back(MoveInstruction(swp, MoveInstructionType::FREESPACE));
  }

  return program;
}

// Initialize one-joint, straight-line trajectory
CompositeInstruction createStraightTrajectory()
{
  const int num = 10;
  const double max = 2.0;

  std::vector<tesseract::common::JointId> joint_ids = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"
  };

  CompositeInstruction program;
  for (int i = 0; i < num; i++)
  {
    StateWaypoint swp{ joint_ids, Eigen::VectorXd::Zero(6) };
    swp.getPosition()[0] = i * max / num;
    program.push_back(MoveInstruction(swp, MoveInstructionType::FREESPACE));
  }

  // leave final velocity/acceleration unset
  StateWaypoint swp{ joint_ids, Eigen::VectorXd::Zero(6) };
  swp.getPosition()[0] = max;
  program.push_back(MoveInstruction(swp, MoveInstructionType::FREESPACE));

  return program;
}

const double INF = std::numeric_limits<double>::infinity();
const double NaN = std::numeric_limits<double>::quiet_NaN();

/** @brief Symmetric limits [-value, value] for all six joints */
Eigen::MatrixX2d symmetricLimits(double value)
{
  Eigen::MatrixX2d limits(6, 2);
  limits.col(0) = Eigen::VectorXd::Constant(6, -value);
  limits.col(1) = Eigen::VectorXd::Constant(6, value);
  return limits;
}

/** @brief The ABB IRB 2400's velocity limits */
Eigen::MatrixX2d velocityLimits()
{
  Eigen::MatrixX2d limits(6, 2);
  limits.col(1) << 2.088, 2.082, 3.27, 3.6, 3.3, 3.078;
  limits.col(0) = -limits.col(1);
  return limits;
}

StateWaypointPoly& waypoint(CompositeInstruction& program, std::size_t i)
{
  return program.flatten(moveFilter)[i].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
}

double endTime(const CompositeInstruction& program)
{
  return program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime();
}

bool same(double a, double b) { return a == b || (std::isnan(a) && std::isnan(b)); }

bool same(const Eigen::VectorXd& a, const Eigen::VectorXd& b)
{
  return a.size() == b.size() && ((a.array() == b.array()) || (a.array().isNaN() && b.array().isNaN())).all();
}

/** @brief Expect identical waypoint states, counting NaN equal to NaN */
void expectSameStates(const CompositeInstruction& actual, const CompositeInstruction& expected)
{
  const auto a = actual.flatten(moveFilter);
  const auto e = expected.flatten(moveFilter);
  ASSERT_EQ(a.size(), e.size());
  for (std::size_t i = 0; i < a.size(); ++i)
  {
    const auto& aw = a[i].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    const auto& ew = e[i].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    EXPECT_TRUE(same(aw.getPosition(), ew.getPosition())) << "waypoint " << i;
    EXPECT_TRUE(same(aw.getVelocity(), ew.getVelocity())) << "waypoint " << i;
    EXPECT_TRUE(same(aw.getAcceleration(), ew.getAcceleration())) << "waypoint " << i;
    EXPECT_TRUE(same(aw.getTime(), ew.getTime())) << "waypoint " << i;
  }
}

/** @brief Collect the messages logged while in scope */
class LogCapture
{
public:
  LogCapture()
    : handler_id_(tesseract::common::addLogRecordHandler(
          [this](const tesseract::common::LogRecord& record) { log_ += record.message + "\n"; }))
  {
  }
  ~LogCapture() { tesseract::common::removeLogRecordHandler(handler_id_); }
  LogCapture(const LogCapture&) = delete;
  LogCapture& operator=(const LogCapture&) = delete;
  LogCapture(LogCapture&&) = delete;
  LogCapture& operator=(LogCapture&&) = delete;

  const std::string& str() const { return log_; }

private:
  std::string log_;
  tesseract::common::LogRecordHandlerId handler_id_;
};

std::vector<double> toVector(const Eigen::VectorXd& v) { return { v.data(), v.data() + v.size() }; }

/**
 * @brief Ruckig's input from waypoint i to waypoint j of the states, in the time between them, within the profile's
 * scaled limits
 */
ruckig::InputParameter<ruckig::DynamicDOFs> ruckigInput(const InstructionsTrajectory& states,
                                                        Eigen::Index i,
                                                        Eigen::Index j,
                                                        const RuckigTrajectorySmoothingCompositeProfile& profile)
{
  ruckig::InputParameter<ruckig::DynamicDOFs> input(6);
  input.min_velocity = toVector(profile.max_velocity_scaling_factor * profile.velocity_limits.col(0));
  input.max_velocity = toVector(profile.max_velocity_scaling_factor * profile.velocity_limits.col(1));
  input.min_acceleration = toVector(profile.max_acceleration_scaling_factor * profile.acceleration_limits.col(0));
  input.max_acceleration = toVector(profile.max_acceleration_scaling_factor * profile.acceleration_limits.col(1));
  input.max_jerk = toVector((-profile.jerk_limits.col(0)).cwiseMin(profile.jerk_limits.col(1)));
  input.current_position = toVector(states.getPosition(i));
  input.current_velocity = toVector(states.getVelocity(i));
  input.current_acceleration = toVector(states.getAcceleration(i));
  input.target_position = toVector(states.getPosition(j));
  input.target_velocity = toVector(states.getVelocity(j));
  input.target_acceleration = toVector(states.getAcceleration(j));
  input.minimum_duration = states.getTimeFromStart(j) - states.getTimeFromStart(i);
  return input;
}

/**
 * @brief Expect Ruckig to reach every waypoint's state from the previous one in exactly the time between them, within
 * the profile's scaled limits
 */
void expectEverySegmentFits(CompositeInstruction program, const RuckigTrajectorySmoothingCompositeProfile& profile)
{
  ruckig::Ruckig<ruckig::DynamicDOFs> otg(6);
  ruckig::Trajectory<ruckig::DynamicDOFs> trajectory(6);
  const InstructionsTrajectory states(program);
  for (Eigen::Index i = 0; i + 1 < states.size(); ++i)
  {
    const auto input = ruckigInput(states, i, i + 1, profile);
    EXPECT_TRUE(otg.validate_input<false>(input, true, true)) << "segment " << i;
    EXPECT_EQ(otg.calculate(input, trajectory), ruckig::Result::Working) << "segment " << i;
    EXPECT_LE(trajectory.get_duration(), *input.minimum_duration) << "segment " << i;
  }
}

/**
 * @brief Ruckig's trajectory from waypoint i to waypoint j of the states, in the time between them, within the
 * profile's scaled limits
 */
ruckig::Trajectory<ruckig::DynamicDOFs> ruckigBetween(const InstructionsTrajectory& states,
                                                      Eigen::Index i,
                                                      Eigen::Index j,
                                                      const RuckigTrajectorySmoothingCompositeProfile& profile)
{
  ruckig::Ruckig<ruckig::DynamicDOFs> otg(6);
  ruckig::Trajectory<ruckig::DynamicDOFs> trajectory(6);
  EXPECT_EQ(otg.calculate(ruckigInput(states, i, j, profile), trajectory), ruckig::Result::Working);
  return trajectory;
}

/**
 * @brief Expect the program's first and last waypoints to be the two of the unsampled program, and every waypoint
 * between them to lie on Ruckig's trajectory between those two at its time. Return that trajectory.
 */
ruckig::Trajectory<ruckig::DynamicDOFs>
expectSamplesOnRuckigTrajectory(CompositeInstruction& program,
                                CompositeInstruction& unsampled,
                                const RuckigTrajectorySmoothingCompositeProfile& profile)
{
  const InstructionsTrajectory states(program);
  const auto last = static_cast<std::size_t>(states.size() - 1);
  for (const auto& [kept, original] : { std::pair<std::size_t, std::size_t>{ 0, 0 }, { last, 1 } })
  {
    EXPECT_TRUE(same(waypoint(program, kept).getPosition(), waypoint(unsampled, original).getPosition()));
    EXPECT_TRUE(same(waypoint(program, kept).getVelocity(), waypoint(unsampled, original).getVelocity()));
    EXPECT_TRUE(same(waypoint(program, kept).getAcceleration(), waypoint(unsampled, original).getAcceleration()));
    EXPECT_TRUE(same(waypoint(program, kept).getTime(), waypoint(unsampled, original).getTime()));
  }

  auto trajectory = ruckigBetween(states, 0, static_cast<Eigen::Index>(last), profile);
  const double start = waypoint(program, 0).getTime();
  std::vector<double> position(6), velocity(6), acceleration(6);
  for (std::size_t k = 1; k < last; ++k)
  {
    trajectory.at_time(waypoint(program, k).getTime() - start, position, velocity, acceleration);
    for (std::size_t j = 0; j < 6; ++j)
    {
      const auto joint = static_cast<Eigen::Index>(j);
      EXPECT_NEAR(waypoint(program, k).getPosition()[joint], position[j], 1e-12) << "waypoint " << k;
      EXPECT_NEAR(waypoint(program, k).getVelocity()[joint], velocity[j], 1e-12) << "waypoint " << k;
      EXPECT_NEAR(waypoint(program, k).getAcceleration()[joint], acceleration[j], 1e-12) << "waypoint " << k;
    }
  }
  return trajectory;
}

class RuckigTrajectorySmoothingUnit : public ::testing::Test
{
protected:
  std::string name_{ "RuckigTrajectorySmoothingUnit" };
  tesseract::common::GeneralResourceLocator::Ptr locator_;
  tesseract::environment::Environment::Ptr env_;
  tesseract::common::ManipulatorInfo manip_;

  void SetUp() override
  {
    locator_ = std::make_shared<tesseract::common::GeneralResourceLocator>();
    auto env = std::make_shared<tesseract::environment::Environment>();

    std::filesystem::path urdf_path(
        locator_->locateResource("package://tesseract/support/urdf/abb_irb2400.urdf")->getFilePath());
    std::filesystem::path srdf_path(
        locator_->locateResource("package://tesseract/support/urdf/abb_irb2400.srdf")->getFilePath());
    EXPECT_TRUE(env->init(urdf_path, srdf_path, locator_));
    env_ = env;

    manip_.manipulator = "manipulator";
    manip_.working_frame = "base_link";
    manip_.tcp_frame = "tool0";
  }

  /** @brief The straight trajectory, timed by ISP */
  CompositeInstruction createTimedProgram() const
  {
    CompositeInstruction program = createStraightTrajectory();
    program.setManipulatorInfo(manip_);

    auto profile = std::make_shared<IterativeSplineParameterizationCompositeProfile>();
    profile->add_points = true;
    profile->override_limits = true;
    profile->velocity_limits = velocityLimits();
    profile->acceleration_limits = symmetricLimits(1);

    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
    EXPECT_TRUE(IterativeSplineParameterization(name_).compute(program, *env_, profiles));
    return program;
  }

  /** @brief A program moving joint_1 through positions at times, at rest at every waypoint */
  CompositeInstruction createRestProgram(const std::vector<double>& positions, const std::vector<double>& times) const
  {
    const std::vector<tesseract::common::JointId> joint_ids = { "joint_1", "joint_2", "joint_3",
                                                                "joint_4", "joint_5", "joint_6" };
    CompositeInstruction program;
    program.setManipulatorInfo(manip_);
    for (std::size_t i = 0; i < positions.size(); ++i)
    {
      StateWaypoint swp{ joint_ids, Eigen::VectorXd::Zero(6) };
      swp.getPosition()[0] = positions[i];
      swp.setVelocity(Eigen::VectorXd::Zero(6));
      swp.setAcceleration(Eigen::VectorXd::Zero(6));
      swp.setTime(times[i]);
      program.push_back(MoveInstruction(swp, MoveInstructionType::FREESPACE));
    }
    return program;
  }

  /** @brief A profile overriding the limits with the ones the ISP pass used, and jerk limits of 1000 */
  static RuckigTrajectorySmoothingCompositeProfile::Ptr createProfile()
  {
    auto profile = std::make_shared<RuckigTrajectorySmoothingCompositeProfile>();
    profile->override_limits = true;
    profile->velocity_limits = velocityLimits();
    profile->acceleration_limits = symmetricLimits(1);
    profile->jerk_limits = symmetricLimits(1000);
    return profile;
  }

  bool smooth(CompositeInstruction& program, const RuckigTrajectorySmoothingCompositeProfile::Ptr& profile) const
  {
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
    return RuckigTrajectorySmoothing(name_).compute(program, *env_, profiles);
  }

  /** @brief Expect smoothing to fail, log every one of messages, and leave the program unchanged */
  void expectRejected(const CompositeInstruction& program,
                      const RuckigTrajectorySmoothingCompositeProfile::Ptr& profile,
                      const std::vector<std::string>& messages) const
  {
    CompositeInstruction smoothed = program;
    std::string log;
    {
      LogCapture capture;
      EXPECT_FALSE(smooth(smoothed, profile));
      log = capture.str();
    }
    for (const auto& message : messages)
      EXPECT_NE(log.find(message), std::string::npos) << "'" << message << "' not in the log: " << log;

    expectSameStates(smoothed, program);
  }
};

TEST_F(RuckigTrajectorySmoothingUnit, profileConstructor)  // NOLINT
{
  RuckigTrajectorySmoothingCompositeProfile profile(2.2, 5);
  EXPECT_NEAR(profile.duration_extension_fraction, 2.2, 1e-6);
  EXPECT_NEAR(profile.max_duration_extension_factor, 5, 1e-6);
}

TEST_F(RuckigTrajectorySmoothingUnit, Example)  // NOLINT
{
  // Create input parameters
  ruckig::InputParameter<3> input;
  input.current_position = { 0.0, 0.0, 0.5 };
  input.current_velocity = { 0.0, -2.2, -0.5 };
  input.current_acceleration = { 0.0, 2.5, -0.5 };

  input.target_position = { 5.0, -2.0, -3.5 };
  input.target_velocity = { 0.0, -0.5, -2.0 };
  input.target_acceleration = { 0.0, 0.0, 0.5 };

  input.max_velocity = { 3.0, 1.0, 3.0 };
  input.max_acceleration = { 3.0, 2.0, 1.0 };
  input.max_jerk = { 4.0, 3.0, 2.0 };

  // Set different constraints for negative direction
  input.min_velocity = { -2.0, -0.5, -3.0 };
  input.min_acceleration = { -2.0, -2.0, -2.0 };

  // We don't need to pass the control rate (cycle time) when using only offline features
  ruckig::Ruckig<3> otg;
  ruckig::Trajectory<3> trajectory;

  // Calculate the trajectory in an offline manner (outside of the control loop)
  ruckig::Result result = otg.calculate(input, trajectory);
  if (result == ruckig::Result::ErrorInvalidInput)
  {
    std::cout << "Invalid input!\n";
    return;
  }

  // Get duration of the trajectory
  std::cout << "Trajectory duration: " << trajectory.get_duration() << " [s].\n";

  double new_time{ 1.0 };

  // Then, we can calculate the kinematic state at a given time
  std::array<double, 3> new_position{}, new_velocity{}, new_acceleration{};
  trajectory.at_time(new_time, new_position, new_velocity, new_acceleration);

  std::cout << "Position at time " << new_time << " [s]: " << new_position[0] << ", " << new_position[1] << ", "
            << new_position[2] << "\n";

  // Get some info about the position extrema of the trajectory
  std::array<ruckig::Bound, 3> position_extrema = trajectory.get_position_extrema();
  std::cout << "Position extremas for DoF 4 are " << position_extrema[2].min << " (min) to " << position_extrema[2].max
            << " (max)\n";
}

TEST_F(RuckigTrajectorySmoothingUnit, RuckigTrajectorySmoothingSolve)  // NOLINT
{
  CompositeInstruction program = createStraightTrajectory();
  program.setManipulatorInfo(manip_);

  {
    // Profile
    auto profile = std::make_shared<IterativeSplineParameterizationCompositeProfile>();
    profile->add_points = true;
    profile->override_limits = true;
    profile->velocity_limits = Eigen::MatrixX2d(6, 2);
    profile->velocity_limits.col(0) << -2.088, -2.082, -3.27, -3.6, -3.3, -3.078;
    profile->velocity_limits.col(1) << 2.088, 2.082, 3.27, 3.6, 3.3, 3.078;
    profile->acceleration_limits = Eigen::MatrixX2d(6, 2);
    profile->acceleration_limits.col(0) = -1 * Eigen::VectorXd::Ones(6);
    profile->acceleration_limits.col(1) = Eigen::VectorXd::Ones(6);

    // Profile Dictionary
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);

    IterativeSplineParameterization time_parameterization(name_);
    EXPECT_TRUE(time_parameterization.compute(program, *env_, profiles));
    ASSERT_LT(program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime(), 5.0);
  }

  // Profile
  auto profile = std::make_shared<RuckigTrajectorySmoothingCompositeProfile>();
  profile->override_limits = true;
  profile->velocity_limits = Eigen::MatrixX2d(6, 2);
  profile->velocity_limits.col(0) << -2.088, -2.082, -3.27, -3.6, -3.3, -3.078;
  profile->velocity_limits.col(1) << 2.088, 2.082, 3.27, 3.6, 3.3, 3.078;
  profile->acceleration_limits = Eigen::MatrixX2d(6, 2);
  profile->acceleration_limits.col(0) = -1 * Eigen::VectorXd::Ones(6);
  profile->acceleration_limits.col(1) = Eigen::VectorXd::Ones(6);
  profile->jerk_limits = Eigen::MatrixX2d(6, 2);
  profile->jerk_limits.col(0) << -1000, -1000, -1000, -1000, -1000, -1000;
  profile->jerk_limits.col(1) << 1000, 1000, 1000, 1000, 1000, 1000;

  // Profile Dictionary
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);

  RuckigTrajectorySmoothing traj_smoothing(name_);
  EXPECT_TRUE(traj_smoothing.compute(program, *env_, profiles));
  expectEverySegmentFits(program, *profile);
}

TEST_F(RuckigTrajectorySmoothingUnit, RuckigTrajectorySmoothingRepeatedPointSolve)  // NOLINT
{
  CompositeInstruction program = createRepeatedPointTrajectory();
  program.setManipulatorInfo(manip_);

  {
    // Profile
    auto profile = std::make_shared<IterativeSplineParameterizationCompositeProfile>();
    profile->add_points = true;
    profile->override_limits = true;
    profile->velocity_limits = Eigen::MatrixX2d(6, 2);
    profile->velocity_limits.col(0) << -2.088, -2.082, -3.27, -3.6, -3.3, -3.078;
    profile->velocity_limits.col(1) << 2.088, 2.082, 3.27, 3.6, 3.3, 3.078;
    profile->acceleration_limits = Eigen::MatrixX2d(6, 2);
    profile->acceleration_limits.col(0) = -1 * Eigen::VectorXd::Ones(6);
    profile->acceleration_limits.col(1) = Eigen::VectorXd::Ones(6);

    // Profile Dictionary
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);

    IterativeSplineParameterization time_parameterization(name_);
    EXPECT_TRUE(time_parameterization.compute(program, *env_, profiles));
    ASSERT_LT(program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime(), 0.001);
  }

  // Profile
  auto profile = std::make_shared<RuckigTrajectorySmoothingCompositeProfile>();
  profile->override_limits = true;
  profile->velocity_limits = Eigen::MatrixX2d(6, 2);
  profile->velocity_limits.col(0) << -2.088, -2.082, -3.27, -3.6, -3.3, -3.078;
  profile->velocity_limits.col(1) << 2.088, 2.082, 3.27, 3.6, 3.3, 3.078;
  profile->acceleration_limits = Eigen::MatrixX2d(6, 2);
  profile->acceleration_limits.col(0) = -1 * Eigen::VectorXd::Ones(6);
  profile->acceleration_limits.col(1) = Eigen::VectorXd::Ones(6);
  profile->jerk_limits = Eigen::MatrixX2d(6, 2);
  profile->jerk_limits.col(0) << -1000, -1000, -1000, -1000, -1000, -1000;
  profile->jerk_limits.col(1) << 1000, 1000, 1000, 1000, 1000, 1000;

  profile->max_velocity_scaling_factor = 0.9;
  profile->max_acceleration_scaling_factor = 0.8;

  // Serialization
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile,
                                                   RuckigTrajectorySmoothingCompositeProfile>(profile,
                                                                                              "RuckigTrajectorySmoothin"
                                                                                              "gCompositeProfile");

  // Profile Dictionary
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);

  RuckigTrajectorySmoothing traj_smoothing(name_);
  EXPECT_EQ(traj_smoothing.getName(), name_);
  EXPECT_TRUE(traj_smoothing.compute(program, *env_, profiles));
  expectEverySegmentFits(program, *profile);

  // Error
  std::string empty_name;
  EXPECT_ANY_THROW(RuckigTrajectorySmoothing(std::move(empty_name)));  // NOLINT
}

TEST_F(RuckigTrajectorySmoothingUnit, FailureLeavesProgramUnchanged)  // NOLINT
{
  // joint_1 starts at rest and moves, so a zero jerk limit makes the first segment impossible at any duration
  auto profile = createProfile();
  profile->jerk_limits.row(0) << 0, 0;
  expectRejected(
      createTimedProgram(), profile, { "waypoint 0 to 1", "ErrorZeroLimits", "maximum duration extension factor 10." });
}

TEST_F(RuckigTrajectorySmoothingUnit, RejectsInvalidDurationExtension)  // NOLINT
{
  const CompositeInstruction program = createTimedProgram();
  for (double fraction : { 1.0, 0.9, NaN })
  {
    auto profile = createProfile();
    profile->duration_extension_fraction = fraction;
    expectRejected(program, profile, { "duration_extension_fraction" });
  }

  for (double factor : { 0.9, INF, NaN })
  {
    auto profile = createProfile();
    profile->max_duration_extension_factor = factor;
    expectRejected(program, profile, { "max_duration_extension_factor" });
  }
}

TEST_F(RuckigTrajectorySmoothingUnit, RejectsInvalidLimits)  // NOLINT
{
  const CompositeInstruction program = createTimedProgram();
  {
    auto profile = createProfile();
    profile->jerk_limits.row(2) << -1000, -1;
    expectRejected(program, profile, { "joint_3", "unset" });
  }
  {
    auto profile = createProfile();
    profile->jerk_limits.col(1).setConstant(-1);
    expectRejected(program, profile, { "joint_1", "unset" });
  }
  {
    auto profile = createProfile();
    profile->jerk_limits(1, 0) = NaN;
    expectRejected(program, profile, { "joint_2", "jerk limits" });
  }
  {
    auto profile = createProfile();
    profile->velocity_limits(1, 1) = NaN;
    expectRejected(program, profile, { "joint_2", "velocity limits" });
  }
  {
    auto profile = createProfile();
    profile->velocity_limits.row(3) << 0, 0;
    expectRejected(program, profile, { "joint_4", "velocity limits" });
  }
  {
    auto profile = createProfile();
    profile->velocity_limits.row(4) << 0.5, 3.3;
    expectRejected(program, profile, { "joint_5", "velocity limits" });
  }
  {
    auto profile = createProfile();
    profile->acceleration_limits.row(4) << -1, -0.5;
    expectRejected(program, profile, { "joint_5", "acceleration limits" });
  }
  {
    auto profile = createProfile();
    profile->acceleration_limits.row(5) << 0, 0;
    profile->jerk_limits.row(5) << -INF, INF;
    expectRejected(program, profile, { "joint_6", "zero acceleration limit" });
  }
  {
    auto profile = createProfile();
    profile->velocity_limits.row(5) << -INF, INF;
    profile->acceleration_limits.row(5) << -INF, INF;
    profile->jerk_limits.row(5) << -INF, INF;
    expectRejected(program, profile, { "joint_6", "infinite velocity limit, an infinite acceleration limit" });
  }
  {
    // One infinite side each is enough
    auto profile = createProfile();
    profile->velocity_limits.row(5) << -3.078, INF;
    profile->acceleration_limits.row(5) << -INF, 1;
    profile->jerk_limits.row(5) << -INF, INF;
    expectRejected(program, profile, { "joint_6", "infinite velocity limit, an infinite acceleration limit" });
  }
  {
    auto profile = createProfile();
    profile->jerk_limits = symmetricLimits(1000).topRows(5);
    expectRejected(program, profile, { "5 rows" });
  }
}

TEST_F(RuckigTrajectorySmoothingUnit, AcceptsZeroAndInfiniteLimits)  // NOLINT
{
  // Only joint_1 moves
  const CompositeInstruction program = createTimedProgram();
  auto expectSmoothed = [this, &program](const RuckigTrajectorySmoothingCompositeProfile::Ptr& profile) {
    CompositeInstruction smoothed = program;
    EXPECT_TRUE(smooth(smoothed, profile));
  };
  {
    auto profile = createProfile();
    profile->jerk_limits = symmetricLimits(INF);
    expectSmoothed(profile);
  }
  {
    auto profile = createProfile();
    profile->jerk_limits.row(0) << -INF, INF;
    expectSmoothed(profile);
  }
  {
    auto profile = createProfile();
    profile->acceleration_limits.row(5) << 0, 0;
    expectSmoothed(profile);
  }
  {
    auto profile = createProfile();
    profile->jerk_limits.row(5) << 0, 0;
    expectSmoothed(profile);
  }
  {
    auto profile = createProfile();
    profile->velocity_limits.row(0) << -INF, INF;
    expectSmoothed(profile);
  }
  {
    auto profile = createProfile();
    profile->acceleration_limits.row(0) << -INF, INF;
    profile->jerk_limits.row(0) << -INF, INF;
    expectSmoothed(profile);
  }
}

TEST_F(RuckigTrajectorySmoothingUnit, AppliesTighterJerkSide)  // NOLINT
{
  const CompositeInstruction program = createTimedProgram();

  CompositeInstruction symmetric = program;
  EXPECT_TRUE(smooth(symmetric, createProfile()));

  // Ruckig takes one jerk limit per joint; a tighter lower limit must slow joint_1 down
  CompositeInstruction asymmetric = program;
  auto profile = createProfile();
  profile->jerk_limits.row(0) << -5, 1000;
  EXPECT_TRUE(smooth(asymmetric, profile));
  EXPECT_GT(endTime(asymmetric), endTime(symmetric));
}

TEST_F(RuckigTrajectorySmoothingUnit, ClampsToAsymmetricVelocityLimits)  // NOLINT
{
  // joint_1 moves backwards at constant velocity, a rounding error past its lower velocity limit of -1
  const std::vector<tesseract::common::JointId> joint_ids = { "joint_1", "joint_2", "joint_3",
                                                              "joint_4", "joint_5", "joint_6" };
  CompositeInstruction program;
  program.setManipulatorInfo(manip_);
  for (int i = 0; i < 2; ++i)
  {
    StateWaypoint swp{ joint_ids, Eigen::VectorXd::Zero(6) };
    swp.getPosition()[0] = -0.45 * i;
    swp.setVelocity(Eigen::VectorXd::Zero(6));
    swp.getVelocity()[0] = -1 - 1e-9;
    swp.setAcceleration(Eigen::VectorXd::Zero(6));
    swp.setTime(0.5 * i);
    program.push_back(MoveInstruction(swp, MoveInstructionType::FREESPACE));
  }

  auto profile = createProfile();
  profile->velocity_limits.row(0) << -1, 2.088;
  EXPECT_TRUE(smooth(program, profile));

  // Clamped into the limits, the segment fits without stretching
  EXPECT_EQ(endTime(program), 0.5);
  EXPECT_EQ(waypoint(program, 1).getVelocity()[0], -1);
}

TEST_F(RuckigTrajectorySmoothingUnit, RejectsInvalidWaypoints)  // NOLINT
{
  const CompositeInstruction program = createTimedProgram();
  const auto profile = createProfile();
  {
    CompositeInstruction invalid = program;
    waypoint(invalid, 2).getPosition().conservativeResize(5);
    expectRejected(invalid, profile, { "waypoint 2", "5 positions" });
  }
  {
    CompositeInstruction invalid = program;
    std::vector<tesseract::common::JointId> joint_ids = waypoint(invalid, 1).getJointIds();
    std::swap(joint_ids[0], joint_ids[1]);
    waypoint(invalid, 1).setJointIds(joint_ids);
    expectRejected(invalid, profile, { "waypoint 1", "joint ids" });
  }
  {
    CompositeInstruction invalid = program;
    waypoint(invalid, 3).setVelocity(Eigen::VectorXd());
    expectRejected(invalid, profile, { "waypoint 3", "0 velocities" });
  }
}

TEST_F(RuckigTrajectorySmoothingUnit, RejectsNonIncreasingTimes)  // NOLINT
{
  const CompositeInstruction program = createTimedProgram();
  const std::size_t last = program.flatten(moveFilter).size() - 1;
  const auto profile = createProfile();
  {
    CompositeInstruction invalid = program;
    waypoint(invalid, 3).setTime(waypoint(invalid, 2).getTime());
    expectRejected(invalid, profile, { "strictly increasing" });
  }
  {
    CompositeInstruction invalid = program;
    waypoint(invalid, last).setTime(NaN);
    expectRejected(invalid, profile, { "strictly increasing" });
  }
  {
    CompositeInstruction invalid = program;
    waypoint(invalid, last).setTime(waypoint(invalid, last - 1).getTime() - 0.1);
    expectRejected(invalid, profile, { "strictly increasing" });
  }
}

TEST_F(RuckigTrajectorySmoothingUnit, MeasuresDurationsFromStartTime)  // NOLINT
{
  // With a jerk limit of 5 this program needs stretching, which depends on the durations
  CompositeInstruction program = createTimedProgram();
  CompositeInstruction shifted = program;
  InstructionsTrajectory shifted_states(shifted);
  for (Eigen::Index i = 0; i < shifted_states.size(); ++i)
    shifted_states.setData(
        i, shifted_states.getVelocity(i), shifted_states.getAcceleration(i), shifted_states.getTimeFromStart(i) + 10);

  auto profile = createProfile();
  profile->jerk_limits = symmetricLimits(5);
  const double input_end_time = endTime(program);
  EXPECT_TRUE(smooth(program, profile));
  EXPECT_TRUE(smooth(shifted, profile));
  EXPECT_GT(endTime(program), input_end_time);

  const InstructionsTrajectory states(program);
  for (Eigen::Index i = 0; i < states.size(); ++i)
  {
    EXPECT_NEAR(shifted_states.getTimeFromStart(i), states.getTimeFromStart(i) + 10, 1e-9) << "waypoint " << i;
    EXPECT_TRUE(shifted_states.getVelocity(i).isApprox(states.getVelocity(i), 1e-9)) << "waypoint " << i;
  }
}

TEST_F(RuckigTrajectorySmoothingUnit, KeepsSegmentThatFitsItsOwnDuration)  // NOLINT
{
  // The 1 rad move needs about 2 s and has 3 s
  const CompositeInstruction program = createRestProgram({ 0, 1e-4, 1.0001 }, { 0, 0.1, 3.1 });
  CompositeInstruction smoothed = program;
  EXPECT_TRUE(smooth(smoothed, createProfile()));
  expectSameStates(smoothed, program);
}

TEST_F(RuckigTrajectorySmoothingUnit, ChecksSegmentLongerThanRuckigLimit)  // NOLINT
{
  // Ruckig fails a trajectory longer than 7600 s, its numerical limit. A longer segment passes when its time-optimal
  // trajectory fits.
  const CompositeInstruction program = createRestProgram({ 0, 0.5, 0.5 }, { 0, 2, 8002 });
  CompositeInstruction smoothed = program;
  EXPECT_TRUE(smooth(smoothed, createProfile()));
  expectSameStates(smoothed, program);
}

TEST_F(RuckigTrajectorySmoothingUnit, StretchesSegmentTooShortForItsOwnDuration)  // NOLINT
{
  // The 0.5 rad move needs about 1.41 s and has 1 s
  CompositeInstruction program = createRestProgram({ 0, 0.5, 0.5 }, { 0, 1, 11 });
  EXPECT_TRUE(smooth(program, createProfile()));

  // Only that segment is stretched, by the first factor that fits: 1.1^4 = 1.4641 > 1.41 > 1.1^3
  EXPECT_NEAR(waypoint(program, 1).getTime(), 1.4641, 1e-12);
  EXPECT_NEAR(waypoint(program, 2).getTime() - waypoint(program, 1).getTime(), 10, 1e-12);
}

TEST_F(RuckigTrajectorySmoothingUnit, ScalesStatesWithTheirSegments)  // NOLINT
{
  // joint_1 cannot cover 0.5 rad in 0.4 s starting and ending at 1 rad/s, so the first segment is stretched
  CompositeInstruction program = createRestProgram({ 0, 0.5, 1.5 }, { 0, 0.4, 1.4 });
  for (std::size_t i = 0; i < 3; ++i)
    waypoint(program, i).getVelocity()[0] = 1;
  waypoint(program, 0).getAcceleration()[0] = 0.5;
  EXPECT_TRUE(smooth(program, createProfile()));

  // A time scaling by f divides velocity by f and acceleration by f^2. A waypoint takes the larger factor of its
  // segments.
  const double f0 = waypoint(program, 1).getTime() / 0.4;
  const double f1 = (waypoint(program, 2).getTime() - waypoint(program, 1).getTime()) / 1.0;
  EXPECT_GT(f0, 1);
  EXPECT_EQ(waypoint(program, 0).getTime(), 0);
  EXPECT_NEAR(waypoint(program, 0).getVelocity()[0], 1 / f0, 1e-9);
  EXPECT_NEAR(waypoint(program, 0).getAcceleration()[0], 0.5 / (f0 * f0), 1e-9);
  EXPECT_NEAR(waypoint(program, 1).getVelocity()[0], 1 / std::max(f0, f1), 1e-9);
  EXPECT_NEAR(waypoint(program, 2).getVelocity()[0], 1 / f1, 1e-9);
}

TEST_F(RuckigTrajectorySmoothingUnit, MatchesAnalyticDuration)  // NOLINT
{
  // joint_1 moves s = 0.5 rad from rest to rest with jerk limit j = 1. Neither the acceleration limit (peak j tau)
  // nor the velocity limit (peak j tau^2) is reached, so the time-optimal motion is four jerk phases of tau, with
  // s = 2 j tau^3.
  const double tau = std::cbrt(0.5 / 2);
  ASSERT_LT(tau, 1);
  const double optimal_duration = 4 * tau;

  CompositeInstruction program = createRestProgram({ 0, 0.5 }, { 0, 1 });
  auto profile = createProfile();
  profile->jerk_limits = symmetricLimits(1);
  EXPECT_TRUE(smooth(program, profile));
  EXPECT_GE(endTime(program), optimal_duration);
  EXPECT_LE(endTime(program), profile->duration_extension_fraction * optimal_duration);
  expectEverySegmentFits(program, *profile);
}

TEST_F(RuckigTrajectorySmoothingUnit, TriesTheMaximumFactor)  // NOLINT
{
  // joint_1's 0.5 rad move gets 1 / 9.9 of its time-optimal duration. Factors of 1.1 reach 1.1^24 = 9.85, below the
  // maximum of 10, so only the maximum itself fits.
  const auto profile = createProfile();
  ruckig::Ruckig<ruckig::DynamicDOFs> otg(6);
  ruckig::InputParameter<ruckig::DynamicDOFs> input(6);
  ruckig::Trajectory<ruckig::DynamicDOFs> trajectory(6);
  input.max_velocity = toVector(profile->velocity_limits.col(1));
  input.max_acceleration = toVector(profile->acceleration_limits.col(1));
  input.max_jerk = toVector(profile->jerk_limits.col(1));
  input.target_position[0] = 0.5;
  ASSERT_EQ(otg.calculate(input, trajectory), ruckig::Result::Working);
  const double duration = trajectory.get_duration() / 9.9;

  CompositeInstruction program = createRestProgram({ 0, 0.5 }, { 0, duration });
  EXPECT_TRUE(smooth(program, profile));
  EXPECT_NEAR(endTime(program), 10 * duration, 1e-12);
}

TEST_F(RuckigTrajectorySmoothingUnit, ChecksOnlyAtFactorOne)  // NOLINT
{
  auto profile = createProfile();
  profile->max_duration_extension_factor = 1;

  const CompositeInstruction fits = createRestProgram({ 0, 0.5 }, { 0, 2 });
  CompositeInstruction smoothed = fits;
  EXPECT_TRUE(smooth(smoothed, profile));
  expectSameStates(smoothed, fits);

  expectRejected(createRestProgram({ 0, 0.5 }, { 0, 1 }), profile, { "maximum duration extension factor 1." });
}

TEST_F(RuckigTrajectorySmoothingUnit, RejectsNonFiniteStates)  // NOLINT
{
  const CompositeInstruction program = createTimedProgram();
  const auto profile = createProfile();
  {
    CompositeInstruction invalid = program;
    waypoint(invalid, 2).getVelocity()[1] = NaN;
    expectRejected(invalid, profile, { "waypoint 2", "not finite" });
  }
  {
    CompositeInstruction invalid = program;
    waypoint(invalid, 1).getAcceleration()[0] = INF;
    expectRejected(invalid, profile, { "waypoint 1", "not finite" });
  }
  {
    CompositeInstruction invalid = program;
    waypoint(invalid, 3).getPosition()[0] = NaN;
    expectRejected(invalid, profile, { "waypoint 3", "not finite" });
  }
  {
    CompositeInstruction invalid = program;
    waypoint(invalid, program.flatten(moveFilter).size() - 1).setTime(INF);
    expectRejected(invalid, profile, { "times must be finite" });
  }
  {
    CompositeInstruction invalid = program;
    waypoint(invalid, 0).setTime(-INF);
    expectRejected(invalid, profile, { "times must be finite" });
  }
}

TEST_F(RuckigTrajectorySmoothingUnit, RejectsInvalidScalingFactors)  // NOLINT
{
  const CompositeInstruction program = createTimedProgram();
  for (double factor : { 0.0, -0.5, 1.1, NaN })
  {
    auto profile = createProfile();
    profile->max_velocity_scaling_factor = factor;
    expectRejected(program, profile, { "max_velocity_scaling_factor" });

    profile = createProfile();
    profile->max_acceleration_scaling_factor = factor;
    expectRejected(program, profile, { "max_acceleration_scaling_factor" });
  }
}

TEST_F(RuckigTrajectorySmoothingUnit, ScalesVelocityAndAccelerationLimits)  // NOLINT
{
  // The 0.5 rad move needs about 1.41 s at an acceleration limit of 1 and has 2 s
  const CompositeInstruction program = createRestProgram({ 0, 0.5 }, { 0, 2 });
  {
    CompositeInstruction smoothed = program;
    EXPECT_TRUE(smooth(smoothed, createProfile()));
    expectSameStates(smoothed, program);
  }
  {
    // At a quarter of the acceleration it needs about 2.83 s
    CompositeInstruction smoothed = program;
    auto profile = createProfile();
    profile->max_acceleration_scaling_factor = 0.25;
    EXPECT_TRUE(smooth(smoothed, profile));
    EXPECT_GT(endTime(smoothed), 2 * std::sqrt(2));
  }
  {
    // At a tenth of the velocity, 0.2088 rad/s, it needs more than 2.39 s
    CompositeInstruction smoothed = program;
    auto profile = createProfile();
    profile->max_velocity_scaling_factor = 0.1;
    EXPECT_TRUE(smooth(smoothed, profile));
    EXPECT_GT(endTime(smoothed), 0.5 / 0.2088);
  }
}

TEST_F(RuckigTrajectorySmoothingUnit, ScalesFirstWaypointIntoScaledLimits)  // NOLINT
{
  // joint_1 starts at 1 rad/s, above a quarter of its 2.088 rad/s limit. The first waypoint is no segment's target.
  CompositeInstruction program = createRestProgram({ 0, 1 }, { 0, 4 });
  waypoint(program, 0).getVelocity()[0] = 1;
  auto profile = createProfile();
  profile->max_velocity_scaling_factor = 0.25;
  EXPECT_TRUE(smooth(program, profile));
  EXPECT_LE(waypoint(program, 0).getVelocity()[0], 0.25 * 2.088);
  expectEverySegmentFits(program, *profile);
}

TEST_F(RuckigTrajectorySmoothingUnit, StretchesSegmentsWithZeroJerkJoint)  // NOLINT
{
  // joint_1 has no jerk, so it keeps its constant 0.125 rad/s and fits a segment only in exactly the time its move
  // takes at that velocity. Ruckig reports a conflict with that zero limit until both segments share joint_2's factor.
  // Ruckig takes that time exact to the last bit, so the values are chosen to scale exactly by a fraction of 2.
  CompositeInstruction program = createRestProgram({ 0, 0.125, 0.1875 }, { 0, 1, 1.5 });
  for (std::size_t i = 0; i < 3; ++i)
    waypoint(program, i).getVelocity()[0] = 0.125;

  // joint_2's 0.5 rad move needs about 1.41 s and has 0.5 s: 4 is the first factor that fits
  waypoint(program, 2).getPosition()[1] = 0.5;
  auto profile = createProfile();
  profile->jerk_limits.row(0) << 0, 0;
  profile->duration_extension_fraction = 2;
  EXPECT_TRUE(smooth(program, profile));

  EXPECT_EQ(waypoint(program, 1).getTime(), 4);
  EXPECT_EQ(endTime(program), 6);
  for (std::size_t i = 0; i < 3; ++i)
    EXPECT_EQ(waypoint(program, i).getVelocity()[0], 0.125 / 4);
  expectEverySegmentFits(program, *profile);
}

TEST_F(RuckigTrajectorySmoothingUnit, WritesRuckigTrajectoryBetweenWaypoints)  // NOLINT
{
  // joint_1 moves 0.5 rad from rest to rest in 4 s, which fits, so the segment is not stretched
  CompositeInstruction program = createRestProgram({ 0, 0.5 }, { 0, 4 });
  auto profile = createProfile();
  profile->jerk_limits = symmetricLimits(1);
  CompositeInstruction unsampled = program;
  ASSERT_TRUE(smooth(unsampled, profile));
  profile->upsample_dt = 0.3;
  ASSERT_TRUE(smooth(program, profile));

  // 4 s in parts of at most 0.3 s: 14 parts of 4 / 14 s, 13 waypoints inserted
  const auto moves = program.flatten(moveFilter);
  ASSERT_EQ(moves.size(), 15);

  // The waypoints kept have the states and times they have without samples, and every waypoint inserted lies on
  // Ruckig's trajectory between them, at equal parts
  const auto ruckig_trajectory = expectSamplesOnRuckigTrajectory(program, unsampled, *profile);
  for (std::size_t k = 1; k < 14; ++k)
  {
    EXPECT_DOUBLE_EQ(waypoint(program, k).getTime(), static_cast<double>(k) * (4.0 / 14));
    EXPECT_GE(waypoint(program, k).getVelocity()[0], 0);  // rest to rest, one direction
    EXPECT_GT(waypoint(program, k).getPosition()[0], waypoint(program, k - 1).getPosition()[0]);
  }

  // The kept pair fits its time. The sample intervals are not checked.
  EXPECT_LE(ruckig_trajectory.get_duration(), 4);
}

TEST_F(RuckigTrajectorySmoothingUnit, InsertsCopiesOfTheNextMove)  // NOLINT
{
  CompositeInstruction program = createRestProgram({ 0, 0.5 }, { 0, 4 });
  auto& next = program.flatten(moveFilter)[1].get().as<MoveInstructionPoly>();
  next.setDescription("next move");
  next.setProfile("next_profile");
  next.getWaypoint().as<StateWaypointPoly>().setEffort(Eigen::VectorXd::Ones(6));
  const boost::uuids::uuid next_uuid = next.getUUID();

  auto profile = createProfile();
  profile->upsample_dt = 1;
  ASSERT_TRUE(smooth(program, profile));

  // 4 s in 4 parts: 3 inserted before the next move
  const auto moves = program.flatten(moveFilter);
  ASSERT_EQ(moves.size(), 5);
  EXPECT_EQ(moves[4].get().as<MoveInstructionPoly>().getUUID(), next_uuid);
  for (std::size_t k = 1; k < 4; ++k)
  {
    const auto& inserted = moves[k].get().as<MoveInstructionPoly>();
    EXPECT_NE(inserted.getUUID(), next_uuid);
    EXPECT_EQ(inserted.getParentUUID(), next_uuid);
    EXPECT_EQ(inserted.getProfile(), "next_profile");
    EXPECT_EQ(inserted.getDescription(), "next move");
    EXPECT_EQ(inserted.getWaypoint().as<StateWaypointPoly>().getEffort().size(), 0);
  }
}

TEST_F(RuckigTrajectorySmoothingUnit, InsertsCopiesKeepingTheNextMovesParent)  // NOLINT
{
  CompositeInstruction program = createRestProgram({ 0, 0.5 }, { 0, 4 });
  auto& next = program.flatten(moveFilter)[1].get().as<MoveInstructionPoly>();
  const boost::uuids::uuid parent = boost::uuids::random_generator()();
  next.setParentUUID(parent);

  auto profile = createProfile();
  profile->upsample_dt = 1;
  ASSERT_TRUE(smooth(program, profile));

  const auto moves = program.flatten(moveFilter);
  ASSERT_EQ(moves.size(), 5);
  for (std::size_t k = 1; k < 4; ++k)
    EXPECT_EQ(moves[k].get().as<MoveInstructionPoly>().getParentUUID(), parent);
}

TEST_F(RuckigTrajectorySmoothingUnit, InsertsNothingInTooShortSegmentBesideLongOne)  // NOLINT
{
  // The first segment is too short for its samples to be timed apart, but gets none, so it is not rejected
  CompositeInstruction program = createRestProgram({ 0, 0, 0.5 }, { 1e6, 1e6 + 1e-10, 1e6 + 4 });
  auto profile = createProfile();
  profile->upsample_dt = 1;
  ASSERT_TRUE(smooth(program, profile));

  // 4 s in 4 parts: 3 inserted before the last move
  const auto moves = program.flatten(moveFilter);
  ASSERT_EQ(moves.size(), 6);
  EXPECT_EQ(waypoint(program, 1).getTime(), 1e6 + 1e-10);
}

TEST_F(RuckigTrajectorySmoothingUnit, InsertsBeforeTheNextMoveInNestedComposites)  // NOLINT
{
  CompositeInstruction flat = createRestProgram({ 0, 0.5, 1 }, { 0, 4, 8 });
  const auto moves = flat.flatten(moveFilter);
  CompositeInstruction a;
  a.push_back(moves[0].get());
  a.push_back(moves[1].get());
  a.push_back(WaitInstruction(1.0));
  CompositeInstruction b;
  b.push_back(moves[2].get());
  CompositeInstruction program;
  program.setManipulatorInfo(manip_);
  program.push_back(a);
  program.push_back(b);

  auto profile = createProfile();
  profile->upsample_dt = 1;
  ASSERT_TRUE(smooth(program, profile));

  // Each segment is 4 s in 4 parts. A holds move 0, the samples of segment 0, move 1 and the wait. B holds the samples
  // of segment 1, then move 2.
  ASSERT_EQ(program.size(), 2);
  const auto& result_a = program[0].as<CompositeInstruction>();
  const auto& result_b = program[1].as<CompositeInstruction>();
  ASSERT_EQ(result_a.size(), 6);
  ASSERT_EQ(result_b.size(), 4);
  const std::vector<double> times_a{ 0, 1, 2, 3, 4 };
  for (std::size_t k = 0; k < times_a.size(); ++k)
    EXPECT_DOUBLE_EQ(result_a[k].as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime(), times_a[k]);
  EXPECT_EQ(result_a[5].getType(), std::type_index(typeid(WaitInstruction)));
  const std::vector<double> times_b{ 5, 6, 7, 8 };
  for (std::size_t k = 0; k < times_b.size(); ++k)
    EXPECT_DOUBLE_EQ(result_b[k].as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime(), times_b[k]);
}

TEST_F(RuckigTrajectorySmoothingUnit, InsertsNothingWhenSegmentsAreShorterThanDt)  // NOLINT
{
  CompositeInstruction unsampled = createRestProgram({ 0, 0.5 }, { 0, 4 });
  CompositeInstruction program = unsampled;
  auto profile = createProfile();
  ASSERT_TRUE(smooth(unsampled, profile));
  profile->upsample_dt = 10;
  ASSERT_TRUE(smooth(program, profile));
  expectSameStates(program, unsampled);
}

TEST_F(RuckigTrajectorySmoothingUnit, RejectsInvalidUpsampleDt)  // NOLINT
{
  const CompositeInstruction program = createRestProgram({ 0, 0.5 }, { 0, 4 });
  for (double dt : { -1.0, NaN, INF })
  {
    auto profile = createProfile();
    profile->upsample_dt = dt;
    expectRejected(program, profile, { "upsample_dt must be finite and not negative" });
  }
}

TEST_F(RuckigTrajectorySmoothingUnit, RejectsDtTooFineForIncreasingTimes)  // NOLINT
{
  auto profile = createProfile();
  profile->upsample_dt = 1e-12;
  expectRejected(createRestProgram({ 0, 0.5 }, { 1e6, 1e6 + 4 }), profile, { "cannot be timed apart" });
}

TEST_F(RuckigTrajectorySmoothingUnit, MeasuresTimeRoundingAtTheLargerEndpoint)  // NOLINT
{
  // With dt 2e-12 the parts are above 4 ulps near 4 but not near -7000, where the start's rounding is the larger
  auto profile = createProfile();
  profile->upsample_dt = 2e-12;
  expectRejected(createRestProgram({ 0, 0.5 }, { -7000, 4 }), profile, { "cannot be timed apart near -7000" });
}

TEST_F(RuckigTrajectorySmoothingUnit, SerializesAndComparesUpsampleDtExactly)  // NOLINT
{
  auto profile = createProfile();
  profile->upsample_dt = 0.25;
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile,
                                                   RuckigTrajectorySmoothingCompositeProfile>(profile,
                                                                                              "RuckigTrajectorySmoothin"
                                                                                              "gCompositeProfileUpsampl"
                                                                                              "eDt");

  auto tiny = createProfile();
  tiny->upsample_dt = 1e-12;
  EXPECT_FALSE(*tiny == *createProfile());
}

TEST_F(RuckigTrajectorySmoothingUnit, RejectsWritingSegmentLongerThanRuckigLimit)  // NOLINT
{
  const CompositeInstruction program = createRestProgram({ 0, 0.5, 0.5 }, { 0, 2, 8002 });
  auto profile = createProfile();
  profile->upsample_dt = 1000;
  expectRejected(program, profile, { "segment from waypoint 1 to 2", "7600 s" });

  profile->upsample_dt = 0;
  CompositeInstruction smoothed = program;
  EXPECT_TRUE(smooth(smoothed, profile));
}

TEST_F(RuckigTrajectorySmoothingUnit, WritesStretchedSegments)  // NOLINT
{
  // joint_1's 0.5 rad move gets 1 / 9.9 of its time-optimal duration, so only the maximum factor fits
  auto profile = createProfile();
  CompositeInstruction short_program = createRestProgram({ 0, 0.5 }, { 0, 1 });
  const auto fastest = ruckigBetween(InstructionsTrajectory(short_program), 0, 1, *profile);
  const double duration = fastest.get_duration() / 9.9;

  CompositeInstruction unsampled = createRestProgram({ 0, 0.5 }, { 0, duration });
  CompositeInstruction program = unsampled;
  ASSERT_TRUE(smooth(unsampled, profile));
  profile->upsample_dt = 0.1;
  ASSERT_TRUE(smooth(program, profile));

  // 10 * duration in parts of at most 0.1 s, the first and last waypoints are the ones kept
  const std::size_t parts = static_cast<std::size_t>(std::ceil(10 * duration / 0.1));
  ASSERT_GT(parts, 2);
  const auto moves = program.flatten(moveFilter);
  ASSERT_EQ(moves.size(), parts + 1);

  // Every time increases, and every waypoint inserted is on Ruckig's trajectory between the ones kept
  expectSamplesOnRuckigTrajectory(program, unsampled, *profile);
  for (std::size_t k = 1; k < parts; ++k)
    EXPECT_GT(waypoint(program, k).getTime(), waypoint(program, k - 1).getTime());
}

TEST_F(RuckigTrajectorySmoothingUnit, StretchesWrittenSegmentLeavingPositionLimits)  // NOLINT
{
  // joint_1 (limits +-3.1416) starts at 3.0 moving at +1 rad/s and ends at rest at 3.1. Braking from 1 rad/s at
  // 1 rad/s^2 takes at least 0.5 rad, so Ruckig's trajectory passes the upper limit. The segment is 10 s long.
  CompositeInstruction program = createRestProgram({ 3.0, 3.1 }, { 0, 10 });
  waypoint(program, 0).setVelocity((Eigen::VectorXd(6) << 1, 0, 0, 0, 0, 0).finished());
  auto profile = createProfile();

  CompositeInstruction unsampled = program;
  ASSERT_TRUE(smooth(unsampled, profile));
  auto unsampled_trajectory = ruckigBetween(InstructionsTrajectory(unsampled), 0, 1, *profile);
  ASSERT_GT(unsampled_trajectory.get_position_extrema()[0].max, 3.1416);

  profile->upsample_dt = 0.1;
  CompositeInstruction written = program;
  ASSERT_TRUE(smooth(written, profile));
  EXPECT_GT(endTime(written), endTime(unsampled));
  for (const auto& move : written.flatten(moveFilter))
    EXPECT_LE(move.get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getPosition()[0],
              3.1416 + 1e-8);

  // Ruckig's own trajectory between the kept waypoints stays within the limits
  auto written_trajectory = ruckigBetween(
      InstructionsTrajectory(written), 0, static_cast<Eigen::Index>(written.flatten(moveFilter).size()) - 1, *profile);
  EXPECT_LE(written_trajectory.get_position_extrema()[0].max, 3.1416 + 1e-8);

  profile->max_duration_extension_factor = 1;
  expectRejected(program, profile, { "joint_1", "position limit" });
}

TEST_F(RuckigTrajectorySmoothingUnit, RejectsWaypointBeyondPositionLimit)  // NOLINT
{
  const CompositeInstruction program = createRestProgram({ 3.0, 3.2 }, { 0, 10 });
  auto profile = createProfile();
  profile->upsample_dt = 0.1;
  expectRejected(program, profile, { "waypoint 1", "joint_1", "position limit" });

  // Without samples the positions are not checked
  profile->upsample_dt = 0;
  CompositeInstruction smoothed = program;
  EXPECT_TRUE(smooth(smoothed, profile));
}

TEST_F(RuckigTrajectorySmoothingUnit, AcceptsWaypointAtPositionLimit)  // NOLINT
{
  // The target is beyond the limit by less than Ruckig's position precision
  CompositeInstruction program = createRestProgram({ 3.0, 3.1416 + 5e-9 }, { 0, 10 });
  auto profile = createProfile();
  profile->upsample_dt = 0.1;
  ASSERT_TRUE(smooth(program, profile));
  EXPECT_EQ(endTime(program), 10);
  const auto moves = program.flatten(moveFilter);
  ASSERT_GT(moves.size(), 2);
  for (std::size_t k = 1; k + 1 < moves.size(); ++k)
    EXPECT_LE(waypoint(program, k).getPosition()[0], 3.1416);
  auto trajectory =
      ruckigBetween(InstructionsTrajectory(program), 0, static_cast<Eigen::Index>(moves.size()) - 1, *profile);
  EXPECT_LE(trajectory.get_position_extrema()[0].max, 3.1416 + 1e-8);
}

TEST_F(RuckigTrajectorySmoothingUnit, IgnoresPositionLimitsOfContinuousJoints)  // NOLINT
{
  // joint_6 becomes continuous with finite limits [-1, 1], which the move to 2 rad is beyond
  auto env = env_->clone();
  auto joint = env->getJoint("joint_6")->clone();
  joint.type = tesseract::scene_graph::JointType::CONTINUOUS;
  joint.limits = std::make_shared<tesseract::scene_graph::JointLimits>(*joint.limits);
  joint.limits->lower = -1;
  joint.limits->upper = 1;
  ASSERT_TRUE(env->applyCommand(std::make_shared<tesseract::environment::ReplaceJointCommand>(joint)));
  env_ = std::move(env);

  CompositeInstruction program = createRestProgram({ 0, 0 }, { 0, 10 });
  waypoint(program, 1).getPosition()[5] = 2;
  auto profile = createProfile();
  profile->upsample_dt = 0.1;
  ASSERT_TRUE(smooth(program, profile));
  EXPECT_EQ(endTime(program), 10);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  tesseract::common::getLogger()->set_level(spdlog::level::debug);
  return RUN_ALL_TESTS();
}
