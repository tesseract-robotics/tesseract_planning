#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <functional>
#include <vector>
#include <Eigen/Geometry>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/resource_locator.h>
#include <tesseract/environment/environment.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/time_parameterization/execution_contract.h>

using namespace tesseract::command_language;
using tesseract::time_parameterization::checkExecutionContract;
using tesseract::time_parameterization::ControllerModel;
using tesseract::time_parameterization::ExecutionContractReport;

namespace
{
std::vector<tesseract::common::JointId> joints()
{
  return { "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6" };
}

/**
 * @brief A rest-to-rest quintic on one joint, q = d (10 s^3 - 15 s^4 + 6 s^5) with s = t / T
 * @details Its largest speed, acceleration and jerk are 15 d / (8 T), 10 d / (sqrt(3) T^2) and 60 d / T^3, the
 * acceleration peaking at s = 1/2 -+ sqrt(3)/6, between any waypoints at the start, the middle and the end.
 */
struct Quintic
{
  double d{ 1.0 };
  double duration{ 2.0 };

  double position(double t) const
  {
    const double s = t / duration;
    return d * s * s * s * (10.0 - (15.0 * s) + (6.0 * s * s));
  }
  double velocity(double t) const
  {
    const double s = t / duration;
    return d * 30.0 * s * s * (1.0 - s) * (1.0 - s) / duration;
  }
  double acceleration(double t) const
  {
    const double s = t / duration;
    return d * 60.0 * s * (1.0 - s) * (1.0 - (2.0 * s)) / (duration * duration);
  }
  double maxVelocity() const { return 15.0 * d / (8.0 * duration); }
  double maxAcceleration() const { return 10.0 * d / (std::sqrt(3.0) * duration * duration); }
  double maxJerk() const { return 60.0 * d / (duration * duration * duration); }
};

/** @brief A program sampling the quintic on joint @p joint at the given times, with exact derivatives */
CompositeInstruction program(const Quintic& quintic, const std::vector<double>& times, Eigen::Index joint = 0)
{
  CompositeInstruction p;
  for (const double t : times)
  {
    StateWaypoint state{ joints(), Eigen::VectorXd::Zero(6) };
    state.getPosition()[joint] = quintic.position(t);
    state.getVelocity() = Eigen::VectorXd::Zero(6);
    state.getVelocity()[joint] = quintic.velocity(t);
    state.getAcceleration() = Eigen::VectorXd::Zero(6);
    state.getAcceleration()[joint] = quintic.acceleration(t);
    state.setTime(t);
    p.push_back(MoveInstruction(state, MoveInstructionType::FREESPACE));
  }
  return p;
}

std::vector<double> evenly(double duration, int intervals)
{
  std::vector<double> times;
  for (int i = 0; i <= intervals; ++i)
    times.push_back(duration * i / intervals);
  return times;
}

/** @brief Limits at the quintic's own maxima on joint 0, and loose elsewhere */
ControllerModel ownLimits(const Quintic& quintic)
{
  ControllerModel controller;
  controller.max_velocity = Eigen::VectorXd::Ones(6);
  controller.max_acceleration = Eigen::VectorXd::Ones(6);
  controller.max_jerk = Eigen::VectorXd::Ones(6);
  controller.max_velocity[0] = quintic.maxVelocity();
  controller.max_acceleration[0] = quintic.maxAcceleration();
  controller.max_jerk[0] = quintic.maxJerk();
  return controller;
}
}  // namespace

TEST(ExecutionContractUnit, SmoothMotionUsesItsLimitsExactly)  // NOLINT
{
  // The setpoints of a rest-to-rest quintic reach its own maxima, to the error of the differences
  const Quintic quintic;
  const ExecutionContractReport report = checkExecutionContract(program(quintic, evenly(2.0, 40)), ownLimits(quintic));
  ASSERT_TRUE(report.error.empty()) << report.error;
  EXPECT_EQ(report.setpoints, 501U);
  EXPECT_NEAR(report.velocity.ratio, 1.0, 1e-4);
  EXPECT_NEAR(report.acceleration.ratio, 1.0, 1e-4);
  // The jerk peaks at the start and the end, where the third difference straddles the held setpoints: it sees the
  // peak only to within one cycle of it
  EXPECT_NEAR(report.jerk.ratio, 1.0, 3e-2);
  EXPECT_LE(report.jerk.ratio, 1.0);
  EXPECT_EQ(report.acceleration.joint, 0);
  EXPECT_TRUE(report.satisfied(1e-2));
  EXPECT_DOUBLE_EQ(report.tool_speed.ratio, 0.0);
}

TEST(ExecutionContractUnit, TorqueFollowsFromTheCommandedMotion)  // NOLINT
{
  // A pendulum on joint 0 against gravity with viscous friction: tau = I a + c v + m g r cos(q). Its largest torque
  // along the exact quintic, found on a dense grid, is the limit; the setpoints reach it to the error of the
  // differences.
  const Quintic quintic{ 1.2, 2.0 };
  constexpr double inertia = 0.6;
  constexpr double damping = 0.3;
  constexpr double hold = 9.81;
  const auto pendulum = [&](double q, double v, double a) {
    return (inertia * a) + (damping * v) + (hold * std::cos(q));
  };

  double peak{ 0 };
  for (int i = 0; i <= 100000; ++i)
  {
    const double t = quintic.duration * i / 100000.0;
    peak = std::max(peak, std::abs(pendulum(quintic.position(t), quintic.velocity(t), quintic.acceleration(t))));
  }

  ControllerModel controller;
  controller.max_torque = Eigen::VectorXd::Constant(6, 1e6);
  controller.max_torque[0] = peak;
  controller.inverse_dynamics = [&](const Eigen::VectorXd& q, const Eigen::VectorXd& v, const Eigen::VectorXd& a) {
    Eigen::VectorXd tau = Eigen::VectorXd::Zero(q.size());
    tau[0] = pendulum(q[0], v[0], a[0]);
    return tau;
  };
  const ExecutionContractReport report = checkExecutionContract(program(quintic, evenly(2.0, 40)), controller);
  ASSERT_TRUE(report.error.empty()) << report.error;
  EXPECT_NEAR(report.torque.ratio, 1.0, 1e-4);
  EXPECT_EQ(report.torque.joint, 0);
  EXPECT_TRUE(report.satisfied());

  // Ten per cent less torque than the motion needs is a violation
  controller.max_torque[0] = 0.9 * peak;
  EXPECT_FALSE(checkExecutionContract(program(quintic, evenly(2.0, 40)), controller).satisfied());

  // Torque limits without the dynamics to check them, or dynamics of the wrong size, are reported
  ControllerModel missing;
  missing.max_torque = Eigen::VectorXd::Ones(6);
  EXPECT_FALSE(checkExecutionContract(program(quintic, evenly(2.0, 40)), missing).error.empty());
  controller.inverse_dynamics = [](const Eigen::VectorXd& /*q*/,
                                   const Eigen::VectorXd& /*v*/,
                                   const Eigen::VectorXd& /*a*/) { return Eigen::VectorXd::Zero(2); };
  EXPECT_FALSE(checkExecutionContract(program(quintic, evenly(2.0, 40)), controller).error.empty());
}

TEST(ExecutionContractUnit, PeaksBetweenWaypointsAreFound)  // NOLINT
{
  // Waypoints at the start, the middle and the end only. The acceleration is zero at all three and peaks between them;
  // the quintic Hermite interpolation reproduces the quintic exactly, so the setpoints find the peak
  const Quintic quintic;
  const ExecutionContractReport report =
      checkExecutionContract(program(quintic, { 0.0, 1.0, 2.0 }), ownLimits(quintic));
  ASSERT_TRUE(report.error.empty()) << report.error;
  EXPECT_NEAR(report.acceleration.ratio, 1.0, 1e-4);
  // It peaks twice, at s = 1/2 -+ sqrt(3)/6, with equal magnitude
  const double first = 1.0 - (2.0 * std::sqrt(3.0) / 6.0);
  EXPECT_LT(std::min(std::abs(report.acceleration.time - first), std::abs(report.acceleration.time - (2.0 - first))),
            0.01);
}

TEST(ExecutionContractUnit, MotionThatDoesNotStartAtRestFails)  // NOLINT
{
  // A constant speed of 0.5 rad/s from the first setpoint: the controller, holding still before, must take the step in
  // one cycle
  CompositeInstruction p;
  for (const double t : { 0.0, 1.0, 2.0 })
  {
    StateWaypoint state{ joints(), Eigen::VectorXd::Zero(6) };
    state.getPosition()[0] = 0.5 * t;
    state.getVelocity() = Eigen::VectorXd::Zero(6);
    state.getVelocity()[0] = 0.5;
    state.getAcceleration() = Eigen::VectorXd::Zero(6);
    state.setTime(t);
    p.push_back(MoveInstruction(state, MoveInstructionType::FREESPACE));
  }
  ControllerModel controller;
  controller.max_velocity = Eigen::VectorXd::Ones(6);
  controller.max_acceleration = Eigen::VectorXd::Constant(6, 10.0);
  const ExecutionContractReport report = checkExecutionContract(p, controller);
  ASSERT_TRUE(report.error.empty()) << report.error;
  EXPECT_NEAR(report.velocity.ratio, 0.5, 1e-9);
  EXPECT_NEAR(report.acceleration.ratio, 0.5 / (0.004 * 10.0), 1e-6);
  EXPECT_FALSE(report.satisfied());
}

TEST(ExecutionContractUnit, PositionsOnlyAreInterpolatedLinearly)  // NOLINT
{
  // Without velocities the waypoints are joined by straight lines, as a controller given only positions would
  CompositeInstruction p;
  for (const double t : { 0.0, 1.0, 1.0, 3.0 })  // a repeated waypoint, as at a segment boundary, is skipped
  {
    StateWaypoint state{ joints(), Eigen::VectorXd::Zero(6) };
    state.getPosition()[2] = (t <= 1.0) ? 0.3 * t : 0.3 + (0.1 * (t - 1.0));
    state.setTime(t);
    p.push_back(MoveInstruction(state, MoveInstructionType::FREESPACE));
  }
  ControllerModel controller;
  controller.max_velocity = Eigen::VectorXd::Ones(6);
  const ExecutionContractReport report = checkExecutionContract(p, controller);
  ASSERT_TRUE(report.error.empty()) << report.error;
  EXPECT_NEAR(report.velocity.ratio, 0.3, 1e-9);
  EXPECT_EQ(report.velocity.joint, 2);
}

TEST(ExecutionContractUnit, InvalidInputIsReported)  // NOLINT
{
  const Quintic quintic;
  ControllerModel controller = ownLimits(quintic);

  controller.cycle_time = 0.0;
  EXPECT_FALSE(checkExecutionContract(program(quintic, evenly(2.0, 4)), controller).error.empty());
  controller.cycle_time = 0.004;

  controller.max_jerk = Eigen::VectorXd::Ones(5);
  EXPECT_FALSE(checkExecutionContract(program(quintic, evenly(2.0, 4)), controller).error.empty());
  controller = ownLimits(quintic);

  // One waypoint, decreasing times, and a waypoint that is not a joint state
  EXPECT_FALSE(checkExecutionContract(program(quintic, { 0.0 }), controller).error.empty());
  EXPECT_FALSE(checkExecutionContract(program(quintic, { 0.0, 1.0, 0.5 }), controller).error.empty());
  CompositeInstruction cartesian = program(quintic, { 0.0, 1.0 });
  cartesian.push_back(MoveInstruction(CartesianWaypoint{ Eigen::Isometry3d::Identity() }, MoveInstructionType::LINEAR));
  const ExecutionContractReport report = checkExecutionContract(cartesian, controller);
  EXPECT_FALSE(report.error.empty());
  EXPECT_FALSE(report.satisfied());
}

class ExecutionContractArmUnit : public ::testing::Test
{
protected:
  tesseract::environment::Environment::Ptr env_;
  std::shared_ptr<const tesseract::kinematics::JointGroup> group_;

  void SetUp() override
  {
    auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
    env_ = std::make_shared<tesseract::environment::Environment>();
    const std::filesystem::path urdf(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.urdf")->getFilePath());
    const std::filesystem::path srdf(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.srdf")->getFilePath());
    ASSERT_TRUE(env_->init(urdf, srdf, locator));
    group_ = env_->getJointGroup("manipulator");
  }
};

TEST_F(ExecutionContractArmUnit, ToolLimitsFollowFromTheJointMotion)  // NOLINT
{
  // Joint 1 turns the arm about the vertical axis through the base, so the tool moves on a circle of radius r with
  // speed r w and acceleration r sqrt(w'^2 + w^4)
  const Quintic quintic{ 0.5, 2.0 };
  const Eigen::Vector3d start =
      group_->calcFwdKin(Eigen::VectorXd::Zero(6)).at(tesseract::common::LinkId("tool0")).translation();
  const double r = start.head<2>().norm();
  double peak_acceleration = 0.0;
  for (int i = 0; i <= 20000; ++i)
  {
    const double t = 2.0 * i / 20000.0;
    const double w = quintic.velocity(t);
    const double dw = quintic.acceleration(t);
    peak_acceleration = std::max(peak_acceleration, r * std::sqrt((dw * dw) + (w * w * w * w)));
  }

  ControllerModel controller;
  controller.tool_link = "tool0";
  controller.max_tool_speed = r * quintic.maxVelocity();
  controller.max_tool_acceleration = peak_acceleration;
  const ExecutionContractReport report =
      checkExecutionContract(program(quintic, evenly(2.0, 40)), controller, group_.get());
  ASSERT_TRUE(report.error.empty()) << report.error;
  EXPECT_NEAR(report.tool_speed.ratio, 1.0, 1e-4);
  EXPECT_NEAR(report.tool_acceleration.ratio, 1.0, 1e-3);
  EXPECT_DOUBLE_EQ(report.position_excess, 0.0);
  EXPECT_TRUE(report.satisfied());

  // Without a tool link or a group, tool limits are not checked
  controller.tool_link.clear();
  EXPECT_DOUBLE_EQ(checkExecutionContract(program(quintic, evenly(2.0, 40)), controller, group_.get()).tool_speed.ratio,
                   0.0);
}

TEST_F(ExecutionContractArmUnit, JointPositionLimitsAreChecked)  // NOLINT
{
  // Joint 1 of this arm is limited to +-pi; a turn of 3.5 rad passes it
  const Quintic quintic{ 3.5, 4.0 };
  const ExecutionContractReport report =
      checkExecutionContract(program(quintic, evenly(4.0, 40)), ControllerModel{}, group_.get());
  ASSERT_TRUE(report.error.empty()) << report.error;
  const double upper = group_->getLimits().joint_limits(0, 1);
  EXPECT_NEAR(report.position_excess, 3.5 - upper, 1e-9);
  EXPECT_FALSE(report.satisfied());
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
