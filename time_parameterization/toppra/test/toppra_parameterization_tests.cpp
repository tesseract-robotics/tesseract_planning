/**
 * @file toppra_parameterization_tests.cpp
 * @brief Tests for the toppra time parameterization against closed-form motion profiles
 *
 * @author Jelle Feringa
 * @date December 5, 2026
 *
 * @copyright Copyright (c) 2026, Jelle Feringa
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/toppra/toppra_parameterization.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization_profiles.h>
#include <tesseract/time_parameterization/toppra/cereal_serialization.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/common/serialization.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/kinematic_group.h>
#include <tesseract/environment/environment.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>

using namespace tesseract::time_parameterization;
using namespace tesseract::command_language;

namespace
{
/** @brief The duration of the fastest rest-to-rest motion over a distance under a velocity and acceleration limit */
double restToRestDuration(double distance, double max_velocity, double max_acceleration)
{
  if (distance >= max_velocity * max_velocity / max_acceleration)
    return (distance / max_velocity) + (max_velocity / max_acceleration);

  return 2.0 * std::sqrt(distance / max_acceleration);
}
}  // namespace

class ToppraParameterizationUnit : public ::testing::Test
{
protected:
  std::string name_{ "ToppraParameterizationUnit" };
  tesseract::common::GeneralResourceLocator::Ptr locator_;
  tesseract::environment::Environment::Ptr env_;
  tesseract::common::ManipulatorInfo manip_;
  /** @brief The report of the last call to compute */
  mutable ToppraParameterizationReport report_;
  std::vector<tesseract::common::JointId> joint_ids_{
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"
  };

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

  /** @brief A program of equally spaced waypoints on the straight joint-space segments between the given corners */
  CompositeInstruction createProgram(const std::vector<Eigen::VectorXd>& corners, int steps_per_segment) const
  {
    CompositeInstruction program;
    program.setManipulatorInfo(manip_);
    auto add = [&](const Eigen::VectorXd& position) {
      program.push_back(
          MoveInstruction(StateWaypoint{ joint_ids_, position }, MoveInstructionType::FREESPACE, "profile_name"));
    };

    add(corners.front());
    for (std::size_t c = 0; c + 1 < corners.size(); ++c)
      for (int i = 1; i <= steps_per_segment; ++i)
        add(corners[c] + ((corners[c + 1] - corners[c]) * static_cast<double>(i) / steps_per_segment));

    return program;
  }

  /** @brief A profile with the same velocity and acceleration limit for every joint */
  static std::shared_ptr<ToppraCompositeProfile> createProfile(double max_velocity, double max_acceleration)
  {
    auto profile = std::make_shared<ToppraCompositeProfile>();
    profile->override_limits = true;
    profile->velocity_limits = Eigen::MatrixX2d(6, 2);
    profile->velocity_limits.col(0) = -max_velocity * Eigen::VectorXd::Ones(6);
    profile->velocity_limits.col(1) = max_velocity * Eigen::VectorXd::Ones(6);
    profile->acceleration_limits = Eigen::MatrixX2d(6, 2);
    profile->acceleration_limits.col(0) = -max_acceleration * Eigen::VectorXd::Ones(6);
    profile->acceleration_limits.col(1) = max_acceleration * Eigen::VectorXd::Ones(6);
    return profile;
  }

  /** @brief Parameterizes the program, and checks that the limits are kept along the whole motion if it succeeds */
  bool compute(CompositeInstruction& program, const std::shared_ptr<ToppraCompositeProfile>& profile) const
  {
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
    const bool success = compute(program, profiles);
    if (success && !profile->allow_best_effort)
      EXPECT_LE(report_.worst_limit_ratio, 1.0 + profile->limit_tolerance);
    return success;
  }

  bool compute(CompositeInstruction& program, const tesseract::common::ProfileDictionary& profiles) const
  {
    ToppraParameterization solver(name_);
    report_ = solver.computeWithReport(program, *env_, profiles);
    return report_.success;
  }

  /** @brief A profile whose joint limits are out of reach, so that only the limits on the tool matter */
  static std::shared_ptr<ToppraCompositeProfile> createToolProfile() { return createProfile(20.0, 500.0); }

  /**
   * @brief A program whose tool center point visits the given positions with a fixed orientation
   * @details The orientation is the one of the tool at the seed. Each position is solved for the joint values
   * closest to those of the position before it.
   */
  CompositeInstruction createCartesianProgram(const std::vector<Eigen::Vector3d>& positions,
                                              const Eigen::VectorXd& seed) const
  {
    auto kinematic_group = env_->getKinematicGroup(manip_.manipulator);
    Eigen::Isometry3d pose = kinematic_group->calcFwdKin(seed).at(manip_.tcp_frame);

    CompositeInstruction program;
    program.setManipulatorInfo(manip_);
    Eigen::VectorXd previous = seed;
    for (const Eigen::Vector3d& position : positions)
    {
      pose.translation() = position;
      const tesseract::kinematics::KinGroupIKInput input(pose, manip_.working_frame, manip_.tcp_frame);
      const auto solutions = kinematic_group->calcInvKin(input, previous);
      EXPECT_FALSE(solutions.empty());
      if (solutions.empty())
        break;

      Eigen::VectorXd closest = solutions.front();
      for (const auto& solution : solutions)
        if ((solution - previous).norm() < (closest - previous).norm())
          closest = solution;

      program.push_back(
          MoveInstruction(StateWaypoint{ joint_ids_, closest }, MoveInstructionType::LINEAR, "profile_name"));
      previous = closest;
    }
    return program;
  }

  /** @brief The joint values used as the centre of the Cartesian test paths, away from the wrist singularity */
  static Eigen::VectorXd cartesianSeed()
  {
    Eigen::VectorXd seed(6);
    seed << 0.0, 0.3, 0.2, 0.0, 0.5, 0.0;
    return seed;
  }

  /** @brief The acceleration of the tool center point at waypoint i, from the positions and times around it */
  Eigen::Vector3d tcpAcceleration(const InstructionsTrajectory& trajectory, Eigen::Index i) const
  {
    const Eigen::Vector3d before = tcpPosition(trajectory.getPosition(i - 1));
    const Eigen::Vector3d here = tcpPosition(trajectory.getPosition(i));
    const Eigen::Vector3d after = tcpPosition(trajectory.getPosition(i + 1));
    const double dt_before = trajectory.getTimeFromStart(i) - trajectory.getTimeFromStart(i - 1);
    const double dt_after = trajectory.getTimeFromStart(i + 1) - trajectory.getTimeFromStart(i);
    return 2.0 * (((after - here) / dt_after) - ((here - before) / dt_before)) / (dt_before + dt_after);
  }

  /** @brief The speed of the tool center point at waypoint i, from the positions and times around it */
  double tcpSpeed(const InstructionsTrajectory& trajectory, Eigen::Index i) const
  {
    const double dt = trajectory.getTimeFromStart(i + 1) - trajectory.getTimeFromStart(i - 1);
    return (tcpPosition(trajectory.getPosition(i + 1)) - tcpPosition(trajectory.getPosition(i - 1))).norm() / dt;
  }

  /** @brief The position of the tool center point in the base frame */
  Eigen::Vector3d tcpPosition(const Eigen::VectorXd& joints) const
  {
    auto jg = env_->getJointGroup(manip_.manipulator);
    return jg->calcFwdKin(joints).at(manip_.tcp_frame).translation();
  }
};

TEST_F(ToppraParameterizationUnit, profileSerialization)  // NOLINT
{
  auto profile = createProfile(1.0, 2.0);
  profile->max_velocity_scaling_factor = 0.5;
  profile->max_acceleration_scaling_factor = 0.25;
  profile->max_translational_velocity = 0.1;
  profile->max_rotational_velocity = 0.2;
  profile->max_translational_acceleration = 0.3;
  profile->max_rotational_acceleration = 0.4;
  profile->cartesian_acceleration_polygon_sides = 32;
  profile->max_path_deviation = 0.02;
  profile->max_grid_step = 0.005;
  profile->limit_tolerance = 1e-4;
  profile->verification_samples = 3;
  profile->max_tightening_rounds = 5;
  profile->allow_best_effort = true;
  profile->min_angle_change = 1e-4;

  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile, ToppraCompositeProfile>(profile,
                                                                                                       "ToppraComposit"
                                                                                                       "eProfile");
  EXPECT_NE(*profile, ToppraCompositeProfile());
}

TEST_F(ToppraParameterizationUnit, singleJointMatchesTrapezoid)  // NOLINT
{
  // Long enough to reach the velocity limit: accelerate, cruise, decelerate
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  goal[0] = 2.0;
  CompositeInstruction program = createProgram({ Eigen::VectorXd::Zero(6), goal }, 200);
  ASSERT_TRUE(compute(program, createProfile(1.0, 1.0)));

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());
  EXPECT_NEAR(trajectory.getTimeFromStart(trajectory.size() - 1), restToRestDuration(2.0, 1.0, 1.0), 1e-6);

  // At rest at both ends
  EXPECT_NEAR(trajectory.getVelocity(0).norm(), 0, 1e-9);
  EXPECT_NEAR(trajectory.getVelocity(trajectory.size() - 1).norm(), 0, 1e-9);

  // The closed-form profile at every waypoint: v = sqrt(2 a s) while accelerating, then the limit, mirrored at the end
  for (Eigen::Index i = 0; i < trajectory.size(); ++i)
  {
    const double s = trajectory.getPosition(i)[0];
    const double expected_velocity = std::min(1.0, std::sqrt(2.0 * std::min(s, 2.0 - s)));
    EXPECT_NEAR(trajectory.getVelocity(i)[0], expected_velocity, 1e-6);
    EXPECT_NEAR(trajectory.getVelocity(i).tail(5).norm(), 0, 1e-9);
  }
  EXPECT_NEAR(trajectory.getAcceleration(10)[0], 1.0, 1e-6);
  EXPECT_NEAR(trajectory.getAcceleration(100)[0], 0.0, 1e-6);
  EXPECT_NEAR(trajectory.getAcceleration(190)[0], -1.0, 1e-6);
}

TEST_F(ToppraParameterizationUnit, singleJointMatchesTriangle)  // NOLINT
{
  // Too short to reach the velocity limit: accelerate, then decelerate
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  goal[1] = 0.5;
  CompositeInstruction program = createProgram({ Eigen::VectorXd::Zero(6), goal }, 50);
  ASSERT_TRUE(compute(program, createProfile(1.0, 1.0)));

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());
  EXPECT_NEAR(trajectory.getTimeFromStart(trajectory.size() - 1), restToRestDuration(0.5, 1.0, 1.0), 1e-6);
  EXPECT_NEAR(trajectory.getVelocity(25)[1], std::sqrt(0.5), 1e-6);
}

TEST_F(ToppraParameterizationUnit, twoWaypoints)  // NOLINT
{
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  goal[0] = 2.0;
  CompositeInstruction program = createProgram({ Eigen::VectorXd::Zero(6), goal }, 1);
  ASSERT_TRUE(compute(program, createProfile(1.0, 1.0)));

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  ASSERT_EQ(trajectory.size(), 2);
  EXPECT_NEAR(trajectory.getTimeFromStart(0), 0, 1e-12);
  EXPECT_NEAR(trajectory.getTimeFromStart(1), restToRestDuration(2.0, 1.0, 1.0), 1e-6);
}

TEST_F(ToppraParameterizationUnit, slowestJointGovernsAndScalingApplies)  // NOLINT
{
  // All joints share one limit, so the joint that travels furthest sets the pace
  Eigen::VectorXd goal(6);
  goal << 2.0, 1.0, 0.5, 0.0, -0.5, 0.25;
  CompositeInstruction program = createProgram({ Eigen::VectorXd::Zero(6), goal }, 200);

  auto profile = createProfile(2.0, 4.0);
  profile->max_velocity_scaling_factor = 0.5;       // 1 rad/s
  profile->max_acceleration_scaling_factor = 0.25;  // 1 rad/s^2
  ASSERT_TRUE(compute(program, profile));

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());
  EXPECT_NEAR(trajectory.getTimeFromStart(trajectory.size() - 1), restToRestDuration(2.0, 1.0, 1.0), 1e-2);

  for (Eigen::Index i = 0; i < trajectory.size(); ++i)
  {
    EXPECT_LE(trajectory.getVelocity(i).cwiseAbs().maxCoeff(), 1.0 + 1e-6);
    EXPECT_LE(trajectory.getAcceleration(i).cwiseAbs().maxCoeff(), 1.0 + 1e-6);
  }
}

TEST_F(ToppraParameterizationUnit, curvedPathKeepsJointLimits)  // NOLINT
{
  // A smooth curve in joint space, sampled densely
  CompositeInstruction program;
  program.setManipulatorInfo(manip_);
  const int num_points = 400;
  for (int i = 0; i <= num_points; ++i)
  {
    const double u = static_cast<double>(i) / num_points;
    Eigen::VectorXd position(6);
    position << 1.5 * u, 0.4 * std::sin(2 * M_PI * u), 0.3 * std::cos(2 * M_PI * u), 0.5 * u * u, -0.3 * u,
        0.2 * std::sin(4 * M_PI * u);
    program.push_back(
        MoveInstruction(StateWaypoint{ joint_ids_, position }, MoveInstructionType::FREESPACE, "profile_name"));
  }

  ASSERT_TRUE(compute(program, createProfile(1.0, 2.0)));

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());
  EXPECT_NEAR(trajectory.getVelocity(0).norm(), 0, 1e-9);
  EXPECT_NEAR(trajectory.getVelocity(trajectory.size() - 1).norm(), 0, 1e-9);

  double max_velocity = 0;
  double max_acceleration = 0;
  for (Eigen::Index i = 0; i < trajectory.size(); ++i)
  {
    max_velocity = std::max(max_velocity, trajectory.getVelocity(i).cwiseAbs().maxCoeff());
    max_acceleration = std::max(max_acceleration, trajectory.getAcceleration(i).cwiseAbs().maxCoeff());
  }
  EXPECT_LE(max_velocity, 1.0 + 1e-6);
  EXPECT_LE(max_acceleration, 2.0 + 1e-6);
  // Time optimal: some limit is active along the path
  EXPECT_GT(std::max(max_velocity / 1.0, max_acceleration / 2.0), 0.999);

  // The velocities agree with the positions and times: the mean velocity over a segment is the mean of the
  // velocities at its ends, up to the change of acceleration within the segment
  for (Eigen::Index i = 0; i + 1 < trajectory.size(); ++i)
  {
    const double dt = trajectory.getTimeFromStart(i + 1) - trajectory.getTimeFromStart(i);
    const Eigen::VectorXd mean_velocity = (trajectory.getPosition(i + 1) - trajectory.getPosition(i)) / dt;
    const Eigen::VectorXd end_mean = 0.5 * (trajectory.getVelocity(i) + trajectory.getVelocity(i + 1));
    EXPECT_LT((mean_velocity - end_mean).cwiseAbs().maxCoeff(), 2e-2);
  }

  // The accelerations agree with the velocities and times, by central differences. The acceleration jumps where
  // the active limit changes, so a few waypoints next to such a switch are allowed to disagree.
  Eigen::Index disagreeing = 0;
  for (Eigen::Index i = 1; i + 1 < trajectory.size(); ++i)
  {
    const double dt = trajectory.getTimeFromStart(i + 1) - trajectory.getTimeFromStart(i - 1);
    const Eigen::VectorXd difference = (trajectory.getVelocity(i + 1) - trajectory.getVelocity(i - 1)) / dt;
    if ((difference - trajectory.getAcceleration(i)).cwiseAbs().maxCoeff() > 0.1)
      ++disagreeing;
  }
  EXPECT_LT(disagreeing, trajectory.size() / 20);
}

TEST_F(ToppraParameterizationUnit, translationalTcpSpeedLimit)  // NOLINT
{
  // Rotating the first joint moves the tool center point on a circle about the base axis
  Eigen::VectorXd start = Eigen::VectorXd::Zero(6);
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  start[0] = -0.5;
  goal[0] = 0.5;
  CompositeInstruction program = createProgram({ start, goal }, 100);

  const double tcp_speed_limit = 0.05;
  auto profile = createProfile(1.0, 1.0);
  profile->max_translational_velocity = tcp_speed_limit;
  // The tool speed limit is reached within 1.5 mrad of the start: resolve that ramp
  profile->max_grid_step = 1e-3;
  ASSERT_TRUE(compute(program, profile));

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());

  // The closed form: the tool speed limit over the radius is a velocity limit on the first joint
  const Eigen::Vector3d tcp = tcpPosition(start);
  const double radius = std::hypot(tcp.x(), tcp.y());
  ASSERT_GT(radius, 0.5);
  const double duration = trajectory.getTimeFromStart(trajectory.size() - 1);
  EXPECT_NEAR(duration, restToRestDuration(1.0, tcp_speed_limit / radius, 1.0), 1e-3 * duration);
  const Eigen::Index last = trajectory.size() - 1;
  EXPECT_NEAR(trajectory.getVelocity(0).norm(), 0, 1e-9);
  EXPECT_NEAR(trajectory.getVelocity(last).norm(), 0, 1e-9);
  EXPECT_NEAR(trajectory.getTimeFromStart(1), duration - trajectory.getTimeFromStart(last - 1), 1e-9);
  EXPECT_NEAR(trajectory.getVelocity(1)[0], tcp_speed_limit / radius, 1e-9);
  EXPECT_NEAR(trajectory.getVelocity(last - 1)[0], tcp_speed_limit / radius, 1e-9);
  EXPECT_NEAR(trajectory.getVelocity(50)[0], tcp_speed_limit / radius, 1e-9);

  // Independent of the Jacobian: the tool speed from the positions and times of consecutive waypoints
  double max_tcp_speed = 0;
  for (Eigen::Index i = 0; i + 1 < trajectory.size(); ++i)
  {
    const double dt = trajectory.getTimeFromStart(i + 1) - trajectory.getTimeFromStart(i);
    const double distance =
        (tcpPosition(trajectory.getPosition(i + 1)) - tcpPosition(trajectory.getPosition(i))).norm();
    max_tcp_speed = std::max(max_tcp_speed, distance / dt);
  }
  EXPECT_LE(max_tcp_speed, tcp_speed_limit * (1.0 + 1e-6));
  EXPECT_GT(max_tcp_speed, tcp_speed_limit * 0.999);

  // Without the tool speed limit the same motion is much faster
  CompositeInstruction unlimited = createProgram({ start, goal }, 100);
  ASSERT_TRUE(compute(unlimited, createProfile(1.0, 1.0)));
  auto unlimited_flattened = unlimited.flatten(moveFilter);
  const InstructionsTrajectory unlimited_trajectory(unlimited_flattened);
  EXPECT_NEAR(
      unlimited_trajectory.getTimeFromStart(unlimited_trajectory.size() - 1), restToRestDuration(1.0, 1.0, 1.0), 1e-6);
}

TEST_F(ToppraParameterizationUnit, rotationalTcpSpeedLimit)  // NOLINT
{
  // Rotating the first joint turns the tool at the joint velocity
  Eigen::VectorXd start = Eigen::VectorXd::Zero(6);
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  goal[0] = 1.0;
  CompositeInstruction program = createProgram({ start, goal }, 100);

  auto profile = createProfile(1.0, 1.0);
  profile->max_rotational_velocity = 0.2;
  ASSERT_TRUE(compute(program, profile));

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());
  EXPECT_NEAR(trajectory.getTimeFromStart(trajectory.size() - 1), restToRestDuration(1.0, 0.2, 1.0), 1e-2);
  for (Eigen::Index i = 0; i < trajectory.size(); ++i)
    EXPECT_LE(std::abs(trajectory.getVelocity(i)[0]), 0.2 + 1e-6);
}

TEST_F(ToppraParameterizationUnit, tcpAccelerationOnStraightLine)  // NOLINT
{
  // On a straight line all of the acceleration is tangential: accelerate over the first half, brake over the second
  const double length = 0.6;
  const double max_acceleration = 1.0;
  const Eigen::VectorXd seed = cartesianSeed();
  const Eigen::Vector3d centre = tcpPosition(seed);
  std::vector<Eigen::Vector3d> positions;
  for (int i = 0; i <= 300; ++i)
    positions.emplace_back(centre + Eigen::Vector3d(0, (-0.5 * length) + (length * i / 300.0), 0));

  CompositeInstruction program = createCartesianProgram(positions, seed);
  auto profile = createToolProfile();
  profile->max_translational_acceleration = max_acceleration;
  ASSERT_TRUE(compute(program, profile));
  // The polygon lies inside the limit, so nothing needs tightening
  EXPECT_EQ(report_.tightening_rounds, 0);

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());
  const double duration = trajectory.getTimeFromStart(trajectory.size() - 1);
  EXPECT_NEAR(duration, 2.0 * std::sqrt(length / max_acceleration), 2e-3 * duration);

  double largest = 0;
  for (Eigen::Index i = 1; i + 1 < trajectory.size(); ++i)
    largest = std::max(largest, tcpAcceleration(trajectory, i).norm());
  EXPECT_LE(largest, max_acceleration * 1.01);
  EXPECT_GE(largest, max_acceleration * 0.99);
}

TEST_F(ToppraParameterizationUnit, tcpAccelerationThroughFilletedCorner)  // NOLINT
{
  // Two straight legs joined by a quarter circle. The fastest motion takes the arc at the constant speed at which
  // the centripetal acceleration alone is at the limit, and brakes down to that speed on the way in.
  const double leg = 0.3;
  const double radius = 0.05;
  const double max_acceleration = 1.0;
  const double step = 0.001;
  const Eigen::VectorXd seed = cartesianSeed();
  const Eigen::Vector3d corner = tcpPosition(seed);

  std::vector<Eigen::Vector3d> positions;
  const int leg_steps = static_cast<int>(std::lround(leg / step));
  const int arc_steps = static_cast<int>(std::lround(0.5 * M_PI * radius / step));
  for (int i = 0; i <= leg_steps; ++i)  // along +y, ending where the arc starts
    positions.emplace_back(corner + Eigen::Vector3d(0, -leg + (leg * i / leg_steps), 0));
  for (int i = 1; i <= arc_steps; ++i)  // a quarter circle about (-radius, 0), turning from +y to -x
  {
    const double angle = 0.5 * M_PI * i / arc_steps;
    positions.emplace_back(corner + Eigen::Vector3d(radius * (std::cos(angle) - 1.0), radius * std::sin(angle), 0));
  }
  for (int i = 1; i <= leg_steps; ++i)  // along -x
    positions.emplace_back(corner + Eigen::Vector3d(-radius - (leg * i / leg_steps), radius, 0));

  CompositeInstruction program = createCartesianProgram(positions, seed);
  auto profile = createToolProfile();
  profile->max_translational_acceleration = max_acceleration;
  profile->max_grid_step = 1e-3;
  ASSERT_TRUE(compute(program, profile));
  // The polygon lies inside the limit, so nothing needs tightening
  EXPECT_EQ(report_.tightening_rounds, 0);

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());

  // The closed form
  const double arc_speed = std::sqrt(max_acceleration * radius);
  const double peak_speed = std::sqrt((max_acceleration * leg) + (0.5 * arc_speed * arc_speed));
  const double leg_time = (peak_speed / max_acceleration) + ((peak_speed - arc_speed) / max_acceleration);
  const double arc_time = 0.5 * M_PI * radius / arc_speed;
  const double duration = trajectory.getTimeFromStart(trajectory.size() - 1);
  EXPECT_NEAR(duration, (2.0 * leg_time) + arc_time, 1e-2 * duration);

  // Halfway round the arc the tool moves at the cornering speed
  EXPECT_NEAR(tcpSpeed(trajectory, leg_steps + (arc_steps / 2)), arc_speed, 1e-2 * arc_speed);

  double largest = 0;
  for (Eigen::Index i = 1; i + 1 < trajectory.size(); ++i)
    largest = std::max(largest, tcpAcceleration(trajectory, i).norm());
  EXPECT_LE(largest, max_acceleration * 1.02);
}

TEST_F(ToppraParameterizationUnit, tcpAccelerationOnCircle)  // NOLINT
{
  // Rotating the first joint moves the tool on a circle of radius r. With x the squared joint velocity and
  // A = a / r, the fastest start is x = A sin(2 theta), which uses the whole limit at every instant and reaches the
  // cornering speed sqrt(A) after a quarter of pi; the stop mirrors it.
  const double angle = 2.0;
  const double max_acceleration = 1.0;
  Eigen::VectorXd start = Eigen::VectorXd::Zero(6);
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  goal[0] = angle;
  const Eigen::Vector3d tcp = tcpPosition(start);
  const double radius = std::hypot(tcp.x(), tcp.y());
  const double scale = max_acceleration / radius;

  // The integral of 1 / sqrt(sin(2 theta)) over [0, pi / 4]
  const double ramp_integral = 1.3110287771460600;
  const double exact = ((2.0 * ramp_integral) + (angle - (0.5 * M_PI))) / std::sqrt(scale);

  double previous_duration = std::numeric_limits<double>::infinity();
  for (const int sides : { 4, 8, 16, 32, 64 })
  {
    CompositeInstruction program = createProgram({ start, goal }, 400);
    auto profile = createToolProfile();
    profile->max_translational_acceleration = max_acceleration;
    profile->cartesian_acceleration_polygon_sides = sides;
    profile->max_grid_step = 1e-3;
    ASSERT_TRUE(compute(program, profile));
    EXPECT_EQ(report_.tightening_rounds, 0);

    auto flattened = program.flatten(moveFilter);
    const InstructionsTrajectory trajectory(flattened);
    const double duration = trajectory.getTimeFromStart(trajectory.size() - 1);

    // Never faster than the exact limit allows, and slower by no more than the polygon gives away
    EXPECT_GE(duration, exact * (1.0 - 2e-3));
    EXPECT_LE(duration, exact * (1.0 + 2e-3) / std::sqrt(std::cos(M_PI / sides)));

    // More sides never slow the motion down
    EXPECT_LE(duration, previous_duration + 1e-9);
    previous_duration = duration;

    // The cornering speed is a corner of the polygon. The motion approaches it without ever exceeding it, and by the
    // middle of the arc it is closer than a polygon with a side in that direction could ever get.
    const double squared_velocity = std::pow(trajectory.getVelocity(200)[0], 2);
    EXPECT_LE(squared_velocity, scale * (1.0 + 1e-6));
    EXPECT_GE(squared_velocity, scale * std::cos(M_PI / sides));

    double largest = 0;
    for (Eigen::Index i = 1; i + 1 < trajectory.size(); ++i)
      largest = std::max(largest, tcpAcceleration(trajectory, i).norm());
    EXPECT_LE(largest, max_acceleration * 1.01);
  }
  // With 64 sides the polygon gives away 0.1% of the limit
  EXPECT_NEAR(previous_duration, exact, 3e-3 * exact);
}

TEST_F(ToppraParameterizationUnit, rotationalTcpAccelerationLimit)  // NOLINT
{
  // Rotating the first joint turns the tool about a fixed axis: its angular acceleration is the joint acceleration
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  goal[0] = 1.0;
  CompositeInstruction program = createProgram({ Eigen::VectorXd::Zero(6), goal }, 100);

  auto profile = createToolProfile();
  profile->max_rotational_acceleration = 0.5;
  ASSERT_TRUE(compute(program, profile));
  // The polygon lies inside the limit, so nothing needs tightening
  EXPECT_EQ(report_.tightening_rounds, 0);

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());
  EXPECT_NEAR(trajectory.getTimeFromStart(trajectory.size() - 1), restToRestDuration(1.0, 20.0, 0.5), 1e-4);
  for (Eigen::Index i = 0; i < trajectory.size(); ++i)
    EXPECT_LE(std::abs(trajectory.getAcceleration(i)[0]), 0.5 + 1e-6);
}

TEST_F(ToppraParameterizationUnit, moveProfilesOverrideToolLimits)  // NOLINT
{
  // A process move between two travel moves, on the circle of the first joint
  Eigen::VectorXd position = Eigen::VectorXd::Zero(6);
  const Eigen::Vector3d tcp = tcpPosition(position);
  const double radius = std::hypot(tcp.x(), tcp.y());

  CompositeInstruction program;
  program.setManipulatorInfo(manip_);
  for (int i = 0; i <= 300; ++i)
  {
    position[0] = 0.005 * i;
    const std::string profile_name = (i > 100 && i <= 200) ? "process" : "travel";
    program.push_back(
        MoveInstruction(StateWaypoint{ joint_ids_, position }, MoveInstructionType::LINEAR, profile_name));
  }

  const double travel_speed = 0.4;
  const double process_speed = 0.05;
  auto composite_profile = createToolProfile();
  composite_profile->max_translational_velocity = travel_speed;
  auto process_profile = std::make_shared<ToppraMoveProfile>();
  process_profile->max_translational_velocity = process_speed;

  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, composite_profile);
  profiles.addProfile(name_, "process", process_profile);
  ASSERT_TRUE(compute(program, profiles));

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());

  // The process stretch runs from waypoint 100 to waypoint 200, both included
  for (Eigen::Index i = 0; i < trajectory.size(); ++i)
  {
    const double limit = (i >= 100 && i <= 200) ? process_speed : travel_speed;
    EXPECT_LE(radius * std::abs(trajectory.getVelocity(i)[0]), limit * (1.0 + 1e-6));
  }
  EXPECT_NEAR(radius * trajectory.getVelocity(150)[0], process_speed, 1e-6);
  EXPECT_NEAR(radius * trajectory.getVelocity(50)[0], travel_speed, 1e-6);
  EXPECT_NEAR(radius * trajectory.getVelocity(250)[0], travel_speed, 1e-6);

  // Infinity lifts the limit of the composite for a move
  auto free_profile = std::make_shared<ToppraMoveProfile>();
  free_profile->max_translational_velocity = std::numeric_limits<double>::infinity();
  profiles.addProfile(name_, "process", free_profile);
  CompositeInstruction lifted = program;
  ASSERT_TRUE(compute(lifted, profiles));
  auto lifted_flattened = lifted.flatten(moveFilter);
  const InstructionsTrajectory lifted_trajectory(lifted_flattened);
  EXPECT_GT(radius * lifted_trajectory.getVelocity(150)[0], travel_speed * 1.5);
  EXPECT_LE(radius * lifted_trajectory.getVelocity(100)[0], travel_speed * (1.0 + 1e-6));
  EXPECT_LE(radius * lifted_trajectory.getVelocity(200)[0], travel_speed * (1.0 + 1e-6));
}

TEST_F(ToppraParameterizationUnit, moveProfilesOverrideToolAcceleration)  // NOLINT
{
  // A straight line of three equal moves. The middle one may accelerate only a quarter as hard as the others.
  const double length = 0.6;
  const double travel_acceleration = 2.0;
  const double process_acceleration = 0.5;
  const Eigen::VectorXd seed = cartesianSeed();
  const Eigen::Vector3d centre = tcpPosition(seed);
  std::vector<Eigen::Vector3d> positions;
  for (int i = 0; i <= 300; ++i)
    positions.emplace_back(centre + Eigen::Vector3d(0, (-0.5 * length) + (length * i / 300.0), 0));

  CompositeInstruction program = createCartesianProgram(positions, seed);
  auto flattened = program.flatten(moveFilter);
  for (std::size_t i = 101; i <= 200; ++i)
    flattened[i].get().as<MoveInstructionPoly>().setProfile("process");

  auto composite_profile = createToolProfile();
  composite_profile->max_translational_acceleration = travel_acceleration;
  auto process_profile = std::make_shared<ToppraMoveProfile>();
  process_profile->max_translational_acceleration = process_acceleration;

  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, composite_profile);
  profiles.addProfile(name_, "process", process_profile);
  ASSERT_TRUE(compute(program, profiles));
  // The polygon lies inside the limit, so nothing needs tightening
  EXPECT_EQ(report_.tightening_rounds, 0);

  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());

  // Each stretch keeps its own limit and uses it. The finite difference at a waypoint where two stretches meet
  // spans both, so those two waypoints are left out.
  double largest_travel = 0;
  double largest_process = 0;
  for (Eigen::Index i = 1; i + 1 < trajectory.size(); ++i)
  {
    if (i == 100 || i == 200)
      continue;

    const double acceleration = tcpAcceleration(trajectory, i).norm();
    if (i > 100 && i < 200)
      largest_process = std::max(largest_process, acceleration);
    else
      largest_travel = std::max(largest_travel, acceleration);
  }
  EXPECT_LE(largest_process, process_acceleration * 1.01);
  EXPECT_GE(largest_process, process_acceleration * 0.99);
  EXPECT_LE(largest_travel, travel_acceleration * 1.01);
  EXPECT_GE(largest_travel, travel_acceleration * 0.99);

  // The closed form: by symmetry the tool is fastest halfway. With a the travel and b the process limit over
  // thirds of the length, the squared speed is 2 a L / 3 at the first junction and 2 a L / 3 + b L / 3 halfway.
  const double third = length / 3.0;
  const double junction_speed = std::sqrt(2.0 * travel_acceleration * third);
  const double peak_speed = std::sqrt((2.0 * travel_acceleration * third) + (process_acceleration * third));
  const double expected =
      2.0 * ((junction_speed / travel_acceleration) + ((peak_speed - junction_speed) / process_acceleration));
  const double duration = trajectory.getTimeFromStart(trajectory.size() - 1);
  EXPECT_NEAR(duration, expected, 5e-3 * duration);
}

TEST_F(ToppraParameterizationUnit, toolSpeedAndAccelerationLimitsTogether)  // NOLINT
{
  // The filleted corner again, now with a speed limit below the speed the legs would otherwise reach: accelerate to
  // the speed limit, hold it, brake to the cornering speed, take the arc, and the same in reverse.
  const double leg = 0.3;
  const double radius = 0.05;
  const double max_acceleration = 1.0;
  const double max_speed = 0.4;
  const double step = 0.001;
  const Eigen::VectorXd seed = cartesianSeed();
  const Eigen::Vector3d corner = tcpPosition(seed);

  std::vector<Eigen::Vector3d> positions;
  const int leg_steps = static_cast<int>(std::lround(leg / step));
  const int arc_steps = static_cast<int>(std::lround(0.5 * M_PI * radius / step));
  for (int i = 0; i <= leg_steps; ++i)
    positions.emplace_back(corner + Eigen::Vector3d(0, -leg + (leg * i / leg_steps), 0));
  for (int i = 1; i <= arc_steps; ++i)
  {
    const double angle = 0.5 * M_PI * i / arc_steps;
    positions.emplace_back(corner + Eigen::Vector3d(radius * (std::cos(angle) - 1.0), radius * std::sin(angle), 0));
  }
  for (int i = 1; i <= leg_steps; ++i)
    positions.emplace_back(corner + Eigen::Vector3d(-radius - (leg * i / leg_steps), radius, 0));

  CompositeInstruction program = createCartesianProgram(positions, seed);
  auto profile = createToolProfile();
  profile->max_translational_acceleration = max_acceleration;
  profile->max_translational_velocity = max_speed;
  profile->max_grid_step = 1e-3;
  ASSERT_TRUE(compute(program, profile));

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());

  const double arc_speed = std::sqrt(max_acceleration * radius);
  const double ramp_up = max_speed * max_speed / (2.0 * max_acceleration);
  const double ramp_down = ((max_speed * max_speed) - (arc_speed * arc_speed)) / (2.0 * max_acceleration);
  ASSERT_GT(leg, ramp_up + ramp_down);
  const double leg_time = (max_speed / max_acceleration) + ((leg - ramp_up - ramp_down) / max_speed) +
                          ((max_speed - arc_speed) / max_acceleration);
  const double arc_time = 0.5 * M_PI * radius / arc_speed;
  const double duration = trajectory.getTimeFromStart(trajectory.size() - 1);
  EXPECT_NEAR(duration, (2.0 * leg_time) + arc_time, 1e-2 * duration);

  double largest_speed = 0;
  double largest_acceleration = 0;
  for (Eigen::Index i = 1; i + 1 < trajectory.size(); ++i)
  {
    largest_speed = std::max(largest_speed, tcpSpeed(trajectory, i));
    largest_acceleration = std::max(largest_acceleration, tcpAcceleration(trajectory, i).norm());
  }
  EXPECT_LE(largest_speed, max_speed * (1.0 + 1e-3));
  EXPECT_GE(largest_speed, max_speed * (1.0 - 1e-3));
  EXPECT_LE(largest_acceleration, max_acceleration * 1.02);
}

TEST_F(ToppraParameterizationUnit, rotationalAccelerationWithTurningAxis)  // NOLINT
{
  // The three wrist joints move together, so the axis about which the tool turns changes along the path
  Eigen::VectorXd start = cartesianSeed();
  Eigen::VectorXd goal = start;
  goal[3] += 1.2;
  goal[4] += 0.8;
  goal[5] -= 1.0;
  CompositeInstruction program = createProgram({ start, goal }, 300);

  const double max_acceleration = 1.5;
  auto profile = createToolProfile();
  profile->max_rotational_acceleration = max_acceleration;
  ASSERT_TRUE(compute(program, profile));
  EXPECT_EQ(report_.worst_limit, "rotational acceleration of the tool center point");
  EXPECT_GT(report_.worst_limit_ratio, 0.98);

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());

  // Independent of the Jacobian: the angular velocity between consecutive waypoints from the rotation between their
  // tool orientations, and the angular acceleration from the change of that velocity
  auto jg = env_->getJointGroup(manip_.manipulator);
  auto orientation = [&](Eigen::Index i) -> Eigen::Matrix3d {
    return jg->calcFwdKin(trajectory.getPosition(i)).at(manip_.tcp_frame).linear();
  };
  auto angular_velocity = [&](Eigen::Index i) -> Eigen::Vector3d {
    const Eigen::AngleAxisd rotation(orientation(i + 1) * orientation(i).transpose());
    return rotation.axis() * rotation.angle() / (trajectory.getTimeFromStart(i + 1) - trajectory.getTimeFromStart(i));
  };

  double largest = 0;
  for (Eigen::Index i = 1; i + 1 < trajectory.size(); ++i)
  {
    const double dt = 0.5 * (trajectory.getTimeFromStart(i + 1) - trajectory.getTimeFromStart(i - 1));
    largest = std::max(largest, (angular_velocity(i) - angular_velocity(i - 1)).norm() / dt);
  }
  EXPECT_LE(largest, max_acceleration * 1.02);
  EXPECT_GE(largest, max_acceleration * 0.95);
}

TEST_F(ToppraParameterizationUnit, limitsAreVerifiedBetweenGridPoints)  // NOLINT
{
  // A curve sampled coarsely and solved on a grid no finer than the waypoints. The solver keeps the limits at the
  // grid points; the curve goes on between them.
  auto create = [this]() {
    CompositeInstruction program;
    program.setManipulatorInfo(manip_);
    const int num_points = 60;
    for (int i = 0; i <= num_points; ++i)
    {
      const double u = static_cast<double>(i) / num_points;
      Eigen::VectorXd position(6);
      position << 1.5 * u, 0.4 * std::sin(2 * M_PI * u), 0.3 * std::cos(2 * M_PI * u), 0.5 * u * u, -0.3 * u,
          0.2 * std::sin(4 * M_PI * u);
      program.push_back(
          MoveInstruction(StateWaypoint{ joint_ids_, position }, MoveInstructionType::FREESPACE, "profile_name"));
    }
    return program;
  };
  auto create_profile = []() {
    auto profile = createProfile(1.0, 2.0);
    profile->max_grid_step = 1.0;
    profile->verification_samples = 4;
    profile->limit_tolerance = 1e-6;
    return profile;
  };

  // Without tightening a limit is exceeded between the grid points, and the parameterization fails
  CompositeInstruction unverified = create();
  auto profile = create_profile();
  profile->max_tightening_rounds = 0;
  EXPECT_FALSE(compute(unverified, profile));
  EXPECT_GT(report_.worst_limit_ratio, 1.0 + 1e-4);
  EXPECT_EQ(report_.tightening_rounds, 0);
  const double excess = report_.worst_limit_ratio;

  // With best effort allowed the trajectory is returned, and the excess is reported
  CompositeInstruction best_effort = create();
  profile = create_profile();
  profile->max_tightening_rounds = 0;
  profile->allow_best_effort = true;
  EXPECT_TRUE(compute(best_effort, profile));
  EXPECT_DOUBLE_EQ(report_.worst_limit_ratio, excess);
  auto best_effort_flattened = best_effort.flatten(moveFilter);
  EXPECT_TRUE(InstructionsTrajectory(best_effort_flattened).isTimeStrictlyIncreasing());

  // Tightening where the limit was exceeded brings the whole motion within the limits
  CompositeInstruction verified = create();
  profile = create_profile();
  ASSERT_TRUE(compute(verified, profile));
  EXPECT_LE(report_.worst_limit_ratio, 1.0 + 1e-6);
  EXPECT_GE(report_.tightening_rounds, 1);
  EXPECT_LE(report_.tightening_rounds, 10);

  // The price is small: the verified motion is barely slower
  auto verified_flattened = verified.flatten(moveFilter);
  const InstructionsTrajectory verified_trajectory(verified_flattened);
  const InstructionsTrajectory best_effort_trajectory(best_effort_flattened);
  const double verified_duration = verified_trajectory.getTimeFromStart(verified_trajectory.size() - 1);
  const double best_effort_duration = best_effort_trajectory.getTimeFromStart(best_effort_trajectory.size() - 1);
  EXPECT_GE(verified_duration, best_effort_duration);
  EXPECT_LE(verified_duration, best_effort_duration * 1.05);
}

TEST_F(ToppraParameterizationUnit, verificationLocatesPeaksBetweenSamples)  // NOLINT
{
  // The curve of limitsAreVerifiedBetweenGridPoints, unverified, so the report gives the largest use as found. A peak
  // between grid points is located wherever a limit comes close, so one sample per interval finds the same maximum as
  // sixty-four.
  auto create = [this]() {
    CompositeInstruction program;
    program.setManipulatorInfo(manip_);
    const int num_points = 60;
    for (int i = 0; i <= num_points; ++i)
    {
      const double u = static_cast<double>(i) / num_points;
      Eigen::VectorXd position(6);
      position << 1.5 * u, 0.4 * std::sin(2 * M_PI * u), 0.3 * std::cos(2 * M_PI * u), 0.5 * u * u, -0.3 * u,
          0.2 * std::sin(4 * M_PI * u);
      program.push_back(
          MoveInstruction(StateWaypoint{ joint_ids_, position }, MoveInstructionType::FREESPACE, "profile_name"));
    }
    return program;
  };
  auto worst = [&](int samples) {
    auto profile = createProfile(1.0, 2.0);
    profile->max_grid_step = 1.0;
    profile->verification_samples = samples;
    profile->max_tightening_rounds = 0;
    profile->allow_best_effort = true;
    CompositeInstruction program = create();
    EXPECT_TRUE(compute(program, profile));
    return report_.worst_limit_ratio;
  };

  const double dense = worst(64);
  EXPECT_GT(dense, 1.0 + 1e-4);
  EXPECT_NEAR(worst(1), dense, 1e-6 * dense);
  EXPECT_NEAR(worst(0), dense, 1e-6 * dense);
}

TEST_F(ToppraParameterizationUnit, moveProfileSerialization)  // NOLINT
{
  auto profile = std::make_shared<ToppraMoveProfile>();
  profile->max_translational_velocity = 0.1;
  profile->max_rotational_velocity = 0.2;
  profile->max_translational_acceleration = 0.3;
  profile->max_rotational_acceleration = 0.4;

  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile, ToppraMoveProfile>(profile,
                                                                                                  "ToppraMoveProfile");
  EXPECT_NE(*profile, ToppraMoveProfile());
}

TEST_F(ToppraParameterizationUnit, sparseWaypointsAreRejected)  // NOLINT
{
  // A sharp corner through three waypoints: the spline through them cuts well away from the straight segments
  Eigen::VectorXd corner = Eigen::VectorXd::Zero(6);
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  corner[0] = 1.0;
  goal[0] = 1.0;
  goal[1] = 1.0;

  CompositeInstruction program = createProgram({ Eigen::VectorXd::Zero(6), corner, goal }, 1);
  EXPECT_FALSE(compute(program, createProfile(1.0, 1.0)));

  // Accepted once the caller allows that much deviation
  auto profile = createProfile(1.0, 1.0);
  profile->max_path_deviation = 1.0;
  EXPECT_TRUE(compute(program, profile));
  auto flattened = program.flatten(moveFilter);
  EXPECT_TRUE(InstructionsTrajectory(flattened).isTimeStrictlyIncreasing());

  // The same corner sampled densely stays within the default deviation
  CompositeInstruction dense = createProgram({ Eigen::VectorXd::Zero(6), corner, goal }, 100);
  ASSERT_TRUE(compute(dense, createProfile(1.0, 1.0)));
  auto dense_flattened = dense.flatten(moveFilter);
  const InstructionsTrajectory dense_trajectory(dense_flattened);
  EXPECT_TRUE(dense_trajectory.isTimeStrictlyIncreasing());
  for (Eigen::Index i = 0; i < dense_trajectory.size(); ++i)
  {
    EXPECT_LE(dense_trajectory.getVelocity(i).cwiseAbs().maxCoeff(), 1.0 + 1e-6);
    EXPECT_LE(dense_trajectory.getAcceleration(i).cwiseAbs().maxCoeff(), 1.0 + 1e-6);
  }
}

TEST_F(ToppraParameterizationUnit, repeatedWaypointsShareOneTime)  // NOLINT
{
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  goal[0] = 2.0;
  CompositeInstruction program;
  program.setManipulatorInfo(manip_);
  for (const Eigen::VectorXd& position : { Eigen::VectorXd(Eigen::VectorXd::Zero(6)),
                                           Eigen::VectorXd(Eigen::VectorXd::Zero(6)),
                                           Eigen::VectorXd(0.5 * goal),
                                           Eigen::VectorXd(0.5 * goal),
                                           goal,
                                           goal })
    program.push_back(
        MoveInstruction(StateWaypoint{ joint_ids_, position }, MoveInstructionType::FREESPACE, "profile_name"));

  ASSERT_TRUE(compute(program, createProfile(1.0, 1.0)));

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  ASSERT_EQ(trajectory.size(), 6);
  EXPECT_NEAR(trajectory.getTimeFromStart(1), 0, 1e-12);
  EXPECT_NEAR(trajectory.getTimeFromStart(2), 0.5 * restToRestDuration(2.0, 1.0, 1.0), 1e-6);
  EXPECT_DOUBLE_EQ(trajectory.getTimeFromStart(3), trajectory.getTimeFromStart(2));
  EXPECT_NEAR(trajectory.getTimeFromStart(5), restToRestDuration(2.0, 1.0, 1.0), 1e-6);
  EXPECT_DOUBLE_EQ(trajectory.getTimeFromStart(5), trajectory.getTimeFromStart(4));
  EXPECT_NEAR(trajectory.getVelocity(3)[0], 1.0, 1e-6);
}

TEST_F(ToppraParameterizationUnit, singleDistinctWaypoint)  // NOLINT
{
  CompositeInstruction program;
  program.setManipulatorInfo(manip_);
  for (int i = 0; i < 3; ++i)
    program.push_back(MoveInstruction(StateWaypoint{ joint_ids_, Eigen::VectorXd::Constant(6, 0.1) },
                                      MoveInstructionType::FREESPACE,
                                      "profile_name"));

  ASSERT_TRUE(compute(program, createProfile(1.0, 1.0)));

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  for (Eigen::Index i = 0; i < trajectory.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(trajectory.getTimeFromStart(i), 0);
    EXPECT_DOUBLE_EQ(trajectory.getVelocity(i).norm(), 0);
    EXPECT_DOUBLE_EQ(trajectory.getAcceleration(i).norm(), 0);
  }
}

TEST_F(ToppraParameterizationUnit, invalidProfileThrows)  // NOLINT
{
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  goal[0] = 1.0;
  CompositeInstruction program = createProgram({ Eigen::VectorXd::Zero(6), goal }, 10);

  auto profile = createProfile(1.0, 1.0);
  profile->max_velocity_scaling_factor = 0.0;
  EXPECT_ANY_THROW(compute(program, profile));  // NOLINT

  profile = createProfile(1.0, 1.0);
  profile->max_acceleration_scaling_factor = 1.5;
  EXPECT_ANY_THROW(compute(program, profile));  // NOLINT

  profile = createProfile(1.0, 1.0);
  profile->max_grid_step = 0.0;
  EXPECT_ANY_THROW(compute(program, profile));  // NOLINT

  profile = createProfile(1.0, 1.0);
  profile->cartesian_acceleration_polygon_sides = 6;
  EXPECT_ANY_THROW(compute(program, profile));  // NOLINT

  profile = createProfile(1.0, 1.0);
  profile->limit_tolerance = -1e-3;
  EXPECT_ANY_THROW(compute(program, profile));  // NOLINT

  profile = createProfile(1.0, 1.0);
  profile->verification_samples = -1;
  EXPECT_ANY_THROW(compute(program, profile));  // NOLINT

  profile = createProfile(1.0, 1.0);
  profile->max_tightening_rounds = -1;
  EXPECT_ANY_THROW(compute(program, profile));  // NOLINT
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
