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

  bool compute(CompositeInstruction& program, const std::shared_ptr<ToppraCompositeProfile>& profile) const
  {
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
    ToppraParameterization solver(name_);
    return solver.compute(program, *env_, profiles);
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
  profile->max_path_deviation = 0.02;
  profile->max_grid_step = 0.005;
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
    position << 1.5 * u, 0.4 * std::sin(2 * EIGEN_PI * u), 0.3 * std::cos(2 * EIGEN_PI * u), 0.5 * u * u, -0.3 * u,
        0.2 * std::sin(4 * EIGEN_PI * u);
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
  EXPECT_TRUE(compute(dense, createProfile(1.0, 1.0)));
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
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
