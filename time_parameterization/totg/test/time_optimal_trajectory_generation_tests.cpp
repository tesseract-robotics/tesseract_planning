/*
 * Copyright (c) 2011, Georgia Tech Research Corporation
 * All rights reserved.
 *
 * Author: Tobias Kunz <tobias@gatech.edu>
 * Date: 05/2012
 *
 * Humanoid Robotics Lab      Georgia Institute of Technology
 * Director: Mike Stilman     http://www.golems.org
 *
 * Algorithm details and publications:
 * http://www.golems.org/node/1570
 *
 * This file is provided under the following "BSD-style" License:
 *   Redistribution and use in source and binary forms, with or
 *   without modification, are permitted provided that the following
 *   conditions are met:
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
 *   CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 *   INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 *   MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *   DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 *   CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *   SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *   LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF
 *   USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 *   AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *   LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *   ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *   POSSIBILITY OF SUCH DAMAGE.
 */

#include <cmath>
#include <limits>
#include <stdexcept>
#include <gtest/gtest.h>
#include <tesseract/time_parameterization/totg/time_optimal_trajectory_generation.h>
#include <tesseract/time_parameterization/totg/time_optimal_trajectory_generation_profiles.h>
#include <tesseract/time_parameterization/totg/cereal_serialization.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/common/serialization.h>
#include <tesseract/environment/environment.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>
#include "totg_test_oracles.h"

using namespace tesseract::time_parameterization;
using namespace tesseract::command_language;

using tesseract::time_parameterization::totg::Path;
using tesseract::time_parameterization::totg::PathData;
using tesseract::time_parameterization::totg::Trajectory;

class TimeOptimalTrajectoryGenerationUnit : public ::testing::Test
{
protected:
  std::string name_{ "TimeOptimalTrajectoryGenerationUnit" };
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

  /** @brief Expect compute to throw a message containing expected, for the override profile after change */
  void expectComputeError(const std::function<void(TimeOptimalTrajectoryGenerationCompositeProfile&)>& change,
                          const std::string& expected) const;
};

TEST_F(TimeOptimalTrajectoryGenerationUnit, test1)  // NOLINT
{
  Eigen::VectorXd waypoint(4);
  std::list<Eigen::VectorXd> waypoints;

  waypoint << 1424.0, 984.999694824219, 2126.0, 0.0;
  waypoints.push_back(waypoint);
  waypoint << 1423.0, 985.000244140625, 2126.0, 0.0;
  waypoints.push_back(waypoint);

  Eigen::VectorXd max_velocities(4);
  max_velocities << 1.3, 0.67, 0.67, 0.5;
  Eigen::VectorXd max_accelerations(4);
  max_accelerations << 0.00249, 0.00249, 0.00249, 0.00249;

  Trajectory trajectory(Path(waypoints, 100.0), max_velocities, max_accelerations, 10.0);
  EXPECT_TRUE(trajectory.isValid());
  EXPECT_DOUBLE_EQ(40.080256821829849, trajectory.getDuration());

  // Test start matches
  PathData path_data = trajectory.getPathData(0);
  Eigen::VectorXd position = trajectory.getPosition(path_data);
  EXPECT_DOUBLE_EQ(1424.0, position[0]);
  EXPECT_DOUBLE_EQ(984.999694824219, position[1]);
  EXPECT_DOUBLE_EQ(2126.0, position[2]);
  EXPECT_DOUBLE_EQ(0.0, position[3]);

  // Test end matches
  path_data = trajectory.getPathData(trajectory.getDuration());
  position = trajectory.getPosition(path_data);
  EXPECT_DOUBLE_EQ(1423.0, position[0]);
  EXPECT_DOUBLE_EQ(985.000244140625, position[1]);
  EXPECT_DOUBLE_EQ(2126.0, position[2]);
  EXPECT_DOUBLE_EQ(0.0, position[3]);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, test2)  // NOLINT
{
  Eigen::VectorXd waypoint(4);
  std::list<Eigen::VectorXd> waypoints;

  waypoint << 1427.0, 368.0, 690.0, 90.0;
  waypoints.push_back(waypoint);
  waypoint << 1427.0, 368.0, 790.0, 90.0;
  waypoints.push_back(waypoint);
  waypoint << 952.499938964844, 433.0, 1051.0, 90.0;
  waypoints.push_back(waypoint);
  waypoint << 452.5, 533.0, 1051.0, 90.0;
  waypoints.push_back(waypoint);
  waypoint << 452.5, 533.0, 951.0, 90.0;
  waypoints.push_back(waypoint);

  Eigen::VectorXd max_velocities(4);
  max_velocities << 1.3, 0.67, 0.67, 0.5;
  Eigen::VectorXd max_accelerations(4);
  max_accelerations << 0.002, 0.002, 0.002, 0.002;

  Trajectory trajectory(Path(waypoints, 100.0), max_velocities, max_accelerations, 10.0);
  EXPECT_TRUE(trajectory.isValid());
  EXPECT_DOUBLE_EQ(1922.1418427445944, trajectory.getDuration());

  // Test start matches
  PathData path_data = trajectory.getPathData(0);
  Eigen::VectorXd position = trajectory.getPosition(path_data);
  EXPECT_DOUBLE_EQ(1427.0, position[0]);
  EXPECT_DOUBLE_EQ(368.0, position[1]);
  EXPECT_DOUBLE_EQ(690.0, position[2]);
  EXPECT_DOUBLE_EQ(90.0, position[3]);

  // Test end matches
  path_data = trajectory.getPathData(trajectory.getDuration());
  position = trajectory.getPosition(path_data);
  EXPECT_DOUBLE_EQ(452.5, position[0]);
  EXPECT_DOUBLE_EQ(533.0, position[1]);
  EXPECT_DOUBLE_EQ(951.0, position[2]);
  EXPECT_DOUBLE_EQ(90.0, position[3]);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, test3)  // NOLINT
{
  Eigen::VectorXd waypoint(4);
  std::list<Eigen::VectorXd> waypoints;

  waypoint << 1427.0, 368.0, 690.0, 90.0;
  waypoints.push_back(waypoint);
  waypoint << 1427.0, 368.0, 790.0, 90.0;
  waypoints.push_back(waypoint);
  waypoint << 952.499938964844, 433.0, 1051.0, 90.0;
  waypoints.push_back(waypoint);
  waypoint << 452.5, 533.0, 1051.0, 90.0;
  waypoints.push_back(waypoint);
  waypoint << 452.5, 533.0, 951.0, 90.0;
  waypoints.push_back(waypoint);

  Eigen::VectorXd max_velocities(4);
  max_velocities << 1.3, 0.67, 0.67, 0.5;
  Eigen::VectorXd max_accelerations(4);
  max_accelerations << 0.002, 0.002, 0.002, 0.002;

  Trajectory trajectory(Path(waypoints, 100.0), max_velocities, max_accelerations);
  EXPECT_TRUE(trajectory.isValid());
  EXPECT_DOUBLE_EQ(1919.5597888812974, trajectory.getDuration());

  // Test start matches
  PathData path_data = trajectory.getPathData(0);
  Eigen::VectorXd position = trajectory.getPosition(path_data);
  EXPECT_DOUBLE_EQ(1427.0, position[0]);
  EXPECT_DOUBLE_EQ(368.0, position[1]);
  EXPECT_DOUBLE_EQ(690.0, position[2]);
  EXPECT_DOUBLE_EQ(90.0, position[3]);

  // Test end matches
  path_data = trajectory.getPathData(trajectory.getDuration());
  position = trajectory.getPosition(path_data);
  EXPECT_DOUBLE_EQ(452.5, position[0]);
  EXPECT_DOUBLE_EQ(533.0, position[1]);
  EXPECT_DOUBLE_EQ(951.0, position[2]);
  EXPECT_DOUBLE_EQ(90.0, position[3]);
}

// Test that totg algorithm doesn't give large acceleration
TEST_F(TimeOptimalTrajectoryGenerationUnit, testLargeAccel)  // NOLINT
{
  double path_tolerance = 0.1;
  double resample_dt = 0.1;
  Eigen::VectorXd waypoint(6);
  std::list<Eigen::VectorXd> waypoints;
  Eigen::VectorXd max_velocities(6);
  Eigen::VectorXd max_accelerations(6);

  // Waypoints
  // clang-format off
  waypoint << 1.6113056281076339,
             -0.21400163389235427,
             -1.974502599739185,
              9.9653618690354051e-12,
             -1.3810916877429624,
              1.5293902838041467;
  waypoints.push_back(waypoint);

  waypoint << 1.6088016187976597,
             -0.21792862470933924,
             -1.9758628799742952,
              0.00010424017303217738,
             -1.3835690515335755,
              1.5279972853269816;
  waypoints.push_back(waypoint);

  waypoint << 1.5887695443178671,
             -0.24934455124521923,
             -1.9867451218551782,
              0.00093816147756670078,
             -1.4033879618584812,
              1.5168532975096607;
  waypoints.push_back(waypoint);

  waypoint << 1.1647412393815282,
             -0.91434018564402375,
             -2.2170946337498498,
              0.018590164397622583,
             -1.8229041212673529,
              1.2809632867583278;
  waypoints.push_back(waypoint);

  // Max velocities
  max_velocities << 0.89535390627300004,
                    0.89535390627300004,
                    0.79587013890930003,
                    0.92022484811399996,
                    0.82074108075029995,
                    1.3927727430915;
  // Max accelerations
  max_accelerations << 0.82673490883799994,
                       0.78539816339699997,
                       0.60883578557700002,
                       3.2074759432319997,
                       1.4398966328939999,
                       4.7292792634680003;
  // clang-format on

  Trajectory parameterized(Path(waypoints, path_tolerance), max_velocities, max_accelerations, 0.001);

  ASSERT_TRUE(parameterized.isValid());

  auto sample_count = static_cast<size_t>(std::ceil(parameterized.getDuration() / resample_dt));
  for (size_t sample = 0; sample <= sample_count; ++sample)
  {
    // always sample the end of the trajectory as well
    double t = std::min(parameterized.getDuration(), static_cast<double>(sample) * resample_dt);
    PathData path_data = parameterized.getPathData(t);
    Eigen::VectorXd acceleration = parameterized.getAcceleration(path_data);

    ASSERT_EQ(acceleration.size(), 6);
    for (std::size_t i = 0; i < 6; ++i)
      EXPECT_NEAR(acceleration(static_cast<Eigen::Index>(i)), 0.0, 100.0)
          << "Invalid acceleration at position " << sample_count << "\n";
  }
}

// Caues the issue below. Workaround is applied when using computeTimestamps interface like in
// testCommandLanguageInterface https://github.com/ros-industrial-consortium/tesseract_planning/issues/27
// TEST(time_optimal_trajectory_generation, test_return_home)
//{
//  Eigen::VectorXd waypoint(6);
//  std::list<Eigen::VectorXd> waypoints;

//  waypoint << 0, 0.7, -2.1, 0, -0.25, 0;
//  waypoints.push_back(waypoint);
//  waypoint << 0, 0, 0, 0, 0, 0;
//  waypoints.push_back(waypoint);
//  waypoint << 0, 0.70001, -2.1, 0, -0.25, 0;
//  waypoints.push_back(waypoint);
//  waypoint << 0, 0, 0, 0, 0, 0.1;
//  waypoints.push_back(waypoint);

//  Eigen::VectorXd max_velocities(6);
//  max_velocities.setOnes();
//  Eigen::VectorXd max_accelerations(6);
//  max_accelerations.setOnes();

//  Trajectory trajectory(Path(waypoints, 0.001), max_velocities, max_accelerations, 0.001);
//  EXPECT_TRUE(trajectory.isValid());
//}

TEST_F(TimeOptimalTrajectoryGenerationUnit, profileConstructor)  // NOLINT
{
  TimeOptimalTrajectoryGenerationCompositeProfile profile(3, 5, 0.001, 0.1);
  EXPECT_NEAR(profile.max_velocity_scaling_factor, 3, 1e-6);
  EXPECT_NEAR(profile.max_acceleration_scaling_factor, 5, 1e-6);
  EXPECT_NEAR(profile.path_tolerance, 0.001, 1e-6);
  EXPECT_NEAR(profile.min_angle_change, 0.1, 1e-6);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, testCommandLanguageInterface)  // NOLINT
{
  CompositeInstruction program;
  program.setManipulatorInfo(manip_);

  Eigen::VectorXd waypoint(6);
  std::list<Eigen::VectorXd> waypoints;

  std::vector<tesseract::common::JointId> joint_ids = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"
  };

  {
    waypoint << 0, 0.7, -2.1, 0, -0.25, 0;
    StateWaypoint wp{ joint_ids, waypoint };
    MoveInstruction plan_f0(wp, MoveInstructionType::FREESPACE, "profile_name");
    plan_f0.setDescription("freespace_motion");
    program.push_back(plan_f0);
  }
  {
    waypoint << 0, 0, 0, 0, 0, 0;
    StateWaypoint wp{ joint_ids, waypoint };
    MoveInstruction plan_f0(wp, MoveInstructionType::FREESPACE, "profile_name");
    plan_f0.setDescription("freespace_motion");
    program.push_back(plan_f0);
  }
  {
    waypoint << 0, 0.70001, -2.1, 0, -0.25, 0;
    StateWaypoint wp{ joint_ids, waypoint };
    MoveInstruction plan_f0(wp, MoveInstructionType::FREESPACE, "profile_name");
    plan_f0.setDescription("freespace_motion");
    program.push_back(plan_f0);
  }
  {
    waypoint << 0, 0, 0, 0, 0, 0.1;
    StateWaypoint wp{ joint_ids, waypoint };
    MoveInstruction plan_f0(wp, MoveInstructionType::FREESPACE, "profile_name");
    plan_f0.setDescription("freespace_motion");
    program.push_back(plan_f0);
  }

  // Profile
  auto profile = std::make_shared<TimeOptimalTrajectoryGenerationCompositeProfile>();
  profile->path_tolerance = 0.001;
  profile->min_angle_change = 1e-3;
  profile->override_limits = true;
  profile->velocity_limits = Eigen::MatrixX2d(6, 2);
  profile->velocity_limits.col(0) = -1 * Eigen::VectorXd::Ones(6);
  profile->velocity_limits.col(1) = Eigen::VectorXd::Ones(6);
  profile->acceleration_limits = Eigen::MatrixX2d(6, 2);
  profile->acceleration_limits.col(0) = -1 * Eigen::VectorXd::Ones(6);
  profile->acceleration_limits.col(1) = Eigen::VectorXd::Ones(6);

  // Serialization
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile,
                                                   TimeOptimalTrajectoryGenerationCompositeProfile>(profile,
                                                                                                    "testCommandLanguag"
                                                                                                    "eInterface");

  // Profile Dictionary
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);

  TimeOptimalTrajectoryGeneration solver(name_);
  EXPECT_EQ(solver.getName(), name_);
  EXPECT_TRUE(solver.compute(program, *env_, profiles));
  test_suite::expectTimesStrictlyIncreasing(program);
  test_suite::expectVelocitiesWithinLimits(program, profile->velocity_limits.col(1));

  // Error
  std::string empty_name;
  EXPECT_ANY_THROW(TimeOptimalTrajectoryGeneration(std::move(empty_name)));  // NOLINT
}

/** @brief A straight trajectory in the first joint, with the given joint ids and number of joints per waypoint */
CompositeInstruction createStraightTrajectory(const std::vector<tesseract::common::JointId>& joint_ids,
                                              Eigen::Index num_joints)
{
  CompositeInstruction program;
  for (int i = 0; i <= 10; i++)
  {
    // Set through the setters: the constructor rejects ids that do not match the positions in size
    StateWaypoint swp;
    swp.setJointIds(joint_ids);
    Eigen::VectorXd position = Eigen::VectorXd::Zero(num_joints);
    position[0] = i * 2.0 / 10;
    swp.setPosition(position);
    program.push_back(MoveInstruction(swp, MoveInstructionType::FREESPACE));
  }
  return program;
}

// Initialize one-joint, straight-line trajectory
CompositeInstruction createStraightTrajectory()
{
  return createStraightTrajectory({ "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6" }, 6);
}

void runTrajectoryContainerInterfaceTest(const std::string& name,
                                         const tesseract::environment::Environment& env,
                                         const tesseract::common::ManipulatorInfo& manip_info,
                                         double path_tolerance)
{
  CompositeInstruction program = createStraightTrajectory();
  program.setManipulatorInfo(manip_info);

  // Profile
  auto profile = std::make_shared<TimeOptimalTrajectoryGenerationCompositeProfile>();
  profile->path_tolerance = path_tolerance;
  profile->min_angle_change = 1e-3;
  profile->override_limits = true;
  profile->velocity_limits = Eigen::MatrixX2d(6, 2);
  profile->velocity_limits.col(0) << -2.088, -2.082, -3.27, -3.6, -3.3, -3.078;
  profile->velocity_limits.col(1) << 2.088, 2.082, 3.27, 3.6, 3.3, 3.078;
  profile->acceleration_limits = Eigen::MatrixX2d(6, 2);
  profile->acceleration_limits.col(0) = -1 * Eigen::VectorXd::Ones(6);
  profile->acceleration_limits.col(1) = Eigen::VectorXd::Ones(6);

  // Profile Dictionary
  tesseract::common::ProfileDictionary profiles;
  ;
  profiles.addProfile(name, DEFAULT_PROFILE_KEY, profile);

  // Solve
  TimeOptimalTrajectoryGeneration solver(name);
  EXPECT_TRUE(solver.compute(program, env, profiles));
  test_suite::expectTimesStrictlyIncreasing(program);
  test_suite::expectVelocitiesWithinLimits(program, profile->velocity_limits.col(1));
  ASSERT_LT(program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime(), 5.0);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, testTrajectoryContainerInterface)  // NOLINT
{
  runTrajectoryContainerInterfaceTest(name_, *env_, manip_, 0.001);
  runTrajectoryContainerInterfaceTest(name_, *env_, manip_, 0.01);
  runTrajectoryContainerInterfaceTest(name_, *env_, manip_, 0.0001);
}

/** @brief Run compute and return the message of the exception it throws, or an empty string if it does not throw */
std::string computeErrorMessage(const std::string& name,
                                const tesseract::environment::Environment& env,
                                const tesseract::common::ManipulatorInfo& manip_info,
                                const TimeOptimalTrajectoryGenerationCompositeProfile::Ptr& profile)
{
  CompositeInstruction program = createStraightTrajectory();
  program.setManipulatorInfo(manip_info);
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name, DEFAULT_PROFILE_KEY, profile);
  TimeOptimalTrajectoryGeneration solver(name);
  try
  {
    solver.compute(program, env, profiles);
  }
  catch (const std::exception& e)
  {
    return e.what();
  }
  return {};
}

/** @brief A profile overriding the limits with symmetric velocity and acceleration limits for six joints */
TimeOptimalTrajectoryGenerationCompositeProfile::Ptr createOverrideProfile()
{
  auto profile = std::make_shared<TimeOptimalTrajectoryGenerationCompositeProfile>();
  profile->override_limits = true;
  profile->velocity_limits = Eigen::RowVector2d(-1, 1).replicate(6, 1);
  profile->acceleration_limits = Eigen::RowVector2d(-1, 1).replicate(6, 1);
  return profile;
}

void TimeOptimalTrajectoryGenerationUnit::expectComputeError(
    const std::function<void(TimeOptimalTrajectoryGenerationCompositeProfile&)>& change,
    const std::string& expected) const
{
  auto profile = createOverrideProfile();
  change(*profile);
  const std::string message = computeErrorMessage(name_, *env_, manip_, profile);
  EXPECT_NE(message.find(expected), std::string::npos) << "expected '" << expected << "', got '" << message << "'";
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, scalingFactorErrorsNameTheirClassAndFactor)  // NOLINT
{
  expectComputeError([](auto& p) { p.max_velocity_scaling_factor = 0.0; },
                     "TimeOptimalTrajectoryGeneration, velocity scale factor");
  expectComputeError([](auto& p) { p.max_acceleration_scaling_factor = 1.5; },
                     "TimeOptimalTrajectoryGeneration, acceleration scale factor");
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, limitRowsMustMatchTheJointCount)  // NOLINT
{
  // Valid signs, so only the row count is wrong
  expectComputeError([](auto& p) { p.velocity_limits = Eigen::RowVector2d(-1, 1).replicate(5, 1); },
                     "velocity limits must have one row per joint");
  expectComputeError([](auto& p) { p.acceleration_limits = Eigen::RowVector2d(-1, 1).replicate(7, 1); },
                     "acceleration limits must have one row per joint");
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, nonPositivePathToleranceIsRejected)  // NOLINT
{
  for (double path_tolerance : { 0.0, -0.1, std::numeric_limits<double>::quiet_NaN() })
    expectComputeError([path_tolerance](auto& p) { p.path_tolerance = path_tolerance; }, "path tolerance");
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, minAngleChangeMustBeFiniteAndNotNegative)  // NOLINT
{
  for (double min_angle_change :
       { -0.001, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN() })
    expectComputeError([min_angle_change](auto& p) { p.min_angle_change = min_angle_change; }, "min angle change");

  // Zero merges only exact duplicates
  auto profile = createOverrideProfile();
  profile->min_angle_change = 0.0;
  EXPECT_EQ(computeErrorMessage(name_, *env_, manip_, profile), "");
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, AccelerationLimitIsRespected)  // NOLINT
{
  const double resample_dt = 0.01;
  const Path path({ Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(1, 1, 0) }, 0.001);
  const Eigen::VectorXd max_accelerations = Eigen::VectorXd::Constant(3, 0.5);
  const Trajectory parameterized(path, Eigen::VectorXd::Constant(3, 0.1), max_accelerations, 0.001);
  ASSERT_TRUE(parameterized.isValid());

  const auto sample_count = static_cast<std::size_t>(std::ceil(parameterized.getDuration() / resample_dt));
  Eigen::VectorXd previous_velocity = Eigen::VectorXd::Zero(3);
  for (std::size_t sample = 0; sample <= sample_count; ++sample)
  {
    const double t = std::min(parameterized.getDuration(), static_cast<double>(sample) * resample_dt);
    const Eigen::VectorXd velocity = parameterized.getVelocity(parameterized.getPathData(t));
    const double acceleration = (velocity - previous_velocity).norm() / resample_dt;
    EXPECT_LT(acceleration, max_accelerations.norm() + 1e-3) << "t = " << t;
    previous_velocity = velocity;
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, signInvertedLimitsAreRejected)  // NOLINT
{
  expectComputeError([](auto& p) { p.velocity_limits(2, 0) = 0.5; }, "velocity limits must have lower <= 0 <= upper");
  expectComputeError([](auto& p) { p.velocity_limits(2, 1) = -0.5; }, "velocity limits must have lower <= 0 <= upper");
  expectComputeError([](auto& p) { p.acceleration_limits(4, 0) = std::numeric_limits<double>::quiet_NaN(); },
                     "acceleration limits must have lower <= 0 <= upper");
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, infiniteLimitsAreRejected)  // NOLINT
{
  // An infinite side is rejected even where the other side would make the joint's limit finite
  expectComputeError([](auto& p) { p.velocity_limits(2, 0) = -std::numeric_limits<double>::infinity(); },
                     "velocity limits must be finite");
  expectComputeError([](auto& p) { p.acceleration_limits(4, 1) = std::numeric_limits<double>::infinity(); },
                     "acceleration limits must be finite");
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, asymmetricLimitsUseTheTighterSide)  // NOLINT
{
  // The straight trajectory moves joint_1 in the positive direction only, so only a tighter lower
  // limit tells the two sides apart.
  auto profile = createOverrideProfile();
  profile->velocity_limits(0, 0) = -0.5;

  CompositeInstruction program = createStraightTrajectory();
  program.setManipulatorInfo(manip_);
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
  TimeOptimalTrajectoryGeneration solver(name_);
  ASSERT_TRUE(solver.compute(program, *env_, profiles));

  Eigen::VectorXd max_velocity = Eigen::VectorXd::Ones(6);
  max_velocity[0] = 0.5;
  test_suite::expectTimesStrictlyIncreasing(program);
  test_suite::expectVelocitiesWithinLimits(program, max_velocity);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, waypointJointsMustMatchTheGroup)  // NOLINT
{
  auto run = [this](CompositeInstruction program) {
    program.setManipulatorInfo(manip_);
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createOverrideProfile());
    TimeOptimalTrajectoryGeneration solver(name_);
    return solver.compute(program, *env_, profiles);
  };

  EXPECT_TRUE(run(createStraightTrajectory()));

  // Waypoints without ids are checked on their size alone
  EXPECT_TRUE(run(createStraightTrajectory({}, 6)));
  EXPECT_FALSE(run(createStraightTrajectory({}, 5)));

  EXPECT_FALSE(run(createStraightTrajectory({ "j1", "j2", "j3", "j4", "j5", "j6" }, 6)));
  EXPECT_FALSE(run(createStraightTrajectory({ "joint_2", "joint_1", "joint_3", "joint_4", "joint_5", "joint_6" }, 6)));
  EXPECT_FALSE(run(createStraightTrajectory({ "joint_1", "joint_2", "joint_3", "joint_4", "joint_5" }, 5)));
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, nonFiniteWaypointsAreRejected)  // NOLINT
{
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createOverrideProfile());
  const double inf = std::numeric_limits<double>::infinity();

  // At the start, in the middle and at the end, in the joint that moves and in one that does not
  for (double bad : { std::numeric_limits<double>::quiet_NaN(), inf, -inf })
  {
    for (std::size_t waypoint : { std::size_t{ 0 }, std::size_t{ 5 }, std::size_t{ 10 } })
    {
      for (Eigen::Index joint : { 0, 3 })
      {
        CompositeInstruction program = createStraightTrajectory();
        program.setManipulatorInfo(manip_);
        auto& swp = program[waypoint].as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
        Eigen::VectorXd position = swp.getPosition();
        position[joint] = bad;
        swp.setPosition(position);
        EXPECT_FALSE(TimeOptimalTrajectoryGeneration(name_).compute(program, *env_, profiles))
            << bad << " at waypoint " << waypoint << ", joint " << joint;
      }
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, testRelevantZeroMaxAccelerationsInvalidateTrajectory)  // NOLINT
{
  const Eigen::Vector2d max_velocity(1, 1);
  const Path path({ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 1) }, 0.1);

  EXPECT_FALSE(Trajectory(path, max_velocity, Eigen::Vector2d(0, 1)).isValid());
  EXPECT_FALSE(Trajectory(path, max_velocity, Eigen::Vector2d(1, 0)).isValid());
  EXPECT_FALSE(Trajectory(path, max_velocity, Eigen::Vector2d(0, 0)).isValid());
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, testIrrelevantZeroMaxAccelerationsDontInvalidateTrajectory)  // NOLINT
{
  const Eigen::Vector2d max_velocity(1, 1);

  EXPECT_TRUE(
      Trajectory(Path({ Eigen::Vector2d(0, 0), Eigen::Vector2d(0, 1) }, 0.1), max_velocity, Eigen::Vector2d(0, 1))
          .isValid());
  EXPECT_TRUE(
      Trajectory(Path({ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0) }, 0.1), max_velocity, Eigen::Vector2d(1, 0))
          .isValid());
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, zeroLimitsOnMovingJointsAreRejected)  // NOLINT
{
  // createStraightTrajectory moves joint_1 only. The limits are valid; it is this program that moves a joint they lock,
  // so compute fails without throwing
  const auto compute = [this](const std::function<void(TimeOptimalTrajectoryGenerationCompositeProfile&)>& change,
                              CompositeInstruction& program) {
    auto profile = createOverrideProfile();
    change(*profile);
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
    bool ok{ false };
    EXPECT_NO_THROW(ok = TimeOptimalTrajectoryGeneration(name_).compute(program, *env_, profiles));  // NOLINT
    return ok;
  };

  CompositeInstruction program = createStraightTrajectory();
  program.setManipulatorInfo(manip_);
  const CompositeInstruction input = program;
  EXPECT_FALSE(compute([](auto& p) { p.acceleration_limits.row(0).setZero(); }, program));
  EXPECT_EQ(program, input);
  EXPECT_FALSE(compute([](auto& p) { p.velocity_limits.row(0).setZero(); }, program));
  EXPECT_EQ(program, input);

  // Zero limits on a joint the program does not move
  EXPECT_TRUE(compute(
      [](auto& p) {
        p.velocity_limits.row(3).setZero();
        p.acceleration_limits.row(3).setZero();
      },
      program));
  test_suite::expectTimesStrictlyIncreasing(program);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, relevantZeroMaxVelocityInvalidatesTrajectory)  // NOLINT
{
  // The second joint moves on the first segment, so its zero limit caps the path velocity at zero there
  const Path path({ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 1), Eigen::Vector2d(2, 1) }, 0.1);
  EXPECT_FALSE(Trajectory(path, Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1)).isValid());

  // A zero limit on a joint the path never moves leaves the trajectory valid
  const Path straight({ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0) }, 0.1);
  const Trajectory trajectory(straight, Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1));
  ASSERT_TRUE(trajectory.isValid());
  EXPECT_TRUE(std::isfinite(trajectory.getDuration()));
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, testTimeStepZeroMakesTrajectoryInvalid)  // NOLINT
{
  const Path path({ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 1) }, 0.1);
  for (double time_step : { 0.0, -0.001 })
    EXPECT_FALSE(Trajectory(path, Eigen::Vector2d(1, 1), Eigen::Vector2d(1, 1), time_step).isValid()) << time_step;
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, limitSizesMustMatchThePathDimension)  // NOLINT
{
  const Path path({ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 1) }, 0.1);
  EXPECT_TRUE(Trajectory(path, Eigen::Vector2d(1, 1), Eigen::Vector2d(1, 1)).isValid());

  for (const Eigen::Index velocity_size : { 1, 2, 3 })
  {
    for (const Eigen::Index acceleration_size : { 1, 2, 3 })
    {
      if (velocity_size == 2 && acceleration_size == 2)
        continue;
      const Trajectory trajectory(path, Eigen::VectorXd::Ones(velocity_size), Eigen::VectorXd::Ones(acceleration_size));
      EXPECT_FALSE(trajectory.isValid()) << velocity_size << " " << acceleration_size;
      EXPECT_EQ(trajectory.getDuration(), 0.0);
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, repeatedLastWaypointAddsNoSegment)  // NOLINT
{
  const Eigen::Vector2d max_velocity(1, 1);
  const Eigen::Vector2d max_acceleration(1, 1);
  const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0.5), Eigen::Vector2d(2, 0.5) };
  std::list<Eigen::VectorXd> repeated = waypoints;
  repeated.push_back(waypoints.back());

  for (double max_deviation : { 0.0, 0.1 })
  {
    // The path is the one without the repeat, and the repeat maps to its end
    const Path reference(waypoints, max_deviation);
    const Path path(repeated, max_deviation);
    const double length = path.getLength();
    EXPECT_EQ(length, reference.getLength()) << max_deviation;
    EXPECT_TRUE(path.getConfig(length) == waypoints.back()) << max_deviation;
    EXPECT_TRUE(path.getTangent(length) == reference.getTangent(length)) << max_deviation;
    EXPECT_TRUE(path.getCurvature(length) == reference.getCurvature(length)) << max_deviation;
    std::vector<double> mapping = reference.getMapping();
    mapping.push_back(length);
    EXPECT_EQ(path.getMapping(), mapping) << max_deviation;
    EXPECT_EQ(path.getSwitchingPoints(), reference.getSwitchingPoints()) << max_deviation;
  }

  const Trajectory reference(Path(waypoints, 0.1), max_velocity, max_acceleration);
  const Trajectory trajectory(Path(repeated, 0.1), max_velocity, max_acceleration);
  ASSERT_TRUE(reference.isValid());
  ASSERT_TRUE(trajectory.isValid());
  EXPECT_EQ(trajectory.getDuration(), reference.getDuration());

  // A last waypoint a hair away from the one before still ends the path
  std::list<Eigen::VectorXd> hair = waypoints;
  hair.emplace_back(waypoints.back() + Eigen::Vector2d(1e-12, 0));
  for (double max_deviation : { 0.0, 0.1 })
  {
    const Path path(hair, max_deviation);
    EXPECT_GT(path.getLength(), Path(waypoints, max_deviation).getLength()) << max_deviation;
    EXPECT_LT((path.getConfig(path.getLength()) - hair.back()).norm(), 1e-14) << max_deviation;
    EXPECT_TRUE(path.getTangent(path.getLength()).allFinite()) << max_deviation;
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathNeedsTwoWaypoints)  // NOLINT
{
  EXPECT_THROW(Path(std::list<Eigen::VectorXd>{}, 0.1), std::invalid_argument);                         // NOLINT
  EXPECT_THROW(Path(std::list<Eigen::VectorXd>{ Eigen::Vector2d(0, 0) }, 0.1), std::invalid_argument);  // NOLINT

  // Waypoints that all coincide leave no segment
  for (double max_deviation : { 0.0, 0.1 })
  {
    for (std::size_t count : { std::size_t{ 2 }, std::size_t{ 3 } })
    {
      EXPECT_THROW(Path(std::list<Eigen::VectorXd>(count, Eigen::Vector2d(1, 0.5)), max_deviation),  // NOLINT
                   std::invalid_argument);
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathNeedsFiniteWaypoints)  // NOLINT
{
  const double inf = std::numeric_limits<double>::infinity();
  for (double bad : { std::numeric_limits<double>::quiet_NaN(), inf, -inf })
  {
    for (std::size_t index : { std::size_t{ 0 }, std::size_t{ 1 }, std::size_t{ 2 } })
    {
      std::vector<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 1), Eigen::Vector2d(2, 1) };
      waypoints[index][0] = bad;
      EXPECT_THROW(Path(std::list<Eigen::VectorXd>(waypoints.begin(), waypoints.end()), 0.1),  // NOLINT
                   std::invalid_argument)
          << bad << " at " << index;
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathNeedsAFiniteLength)  // NOLINT
{
  // Finite waypoints whose differences overflow: in a line, and in a norm
  const std::vector<std::pair<std::list<Eigen::VectorXd>, double>> paths{
    { { Eigen::Vector2d(-1e308, 0), Eigen::Vector2d(1e308, 0) }, 0.0 },
    { { Eigen::Vector2d(0, 0), Eigen::Vector2d(1e200, 1e200) }, 0.0 },
  };
  for (std::size_t i = 0; i < paths.size(); ++i)
  {
    EXPECT_THROW(Path(paths[i].first, paths[i].second), std::invalid_argument) << i;  // NOLINT
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathNeedsFiniteSegmentEnds)  // NOLINT
{
  // Finite waypoints whose sums overflow in a blend's midpoints give blends of finite length whose ends are not
  // finite: at the first corner, and at two inner corners in the second joint
  const std::vector<std::list<Eigen::VectorXd>> paths{
    { Eigen::Vector2d(1e308, 0),
      Eigen::Vector2d(1e308, 1),
      Eigen::Vector2d(0, 2),
      Eigen::Vector2d(0, 3),
      Eigen::Vector2d(1, 3) },
    { Eigen::Vector2d(0, 0),
      Eigen::Vector2d(1, 0),
      Eigen::Vector2d(1, 1e308),
      Eigen::Vector2d(2, 1e308),
      Eigen::Vector2d(3, 0),
      Eigen::Vector2d(4, 0) },
  };
  // Every Path check throws std::invalid_argument, so the message tells this check from the length check
  for (std::size_t i = 0; i < paths.size(); ++i)
  {
    std::string message;
    try
    {
      Path(paths[i], 0.1);
    }
    catch (const std::invalid_argument& e)
    {
      message = e.what();
    }
    EXPECT_NE(message.find("blends with finite ends"), std::string::npos) << i << ": got '" << message << "'";
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathNeedsWaypointsOfOneSize)  // NOLINT
{
  for (std::size_t index : { std::size_t{ 1 }, std::size_t{ 2 } })
  {
    for (Eigen::Index size : { 1, 3 })
    {
      std::vector<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 1), Eigen::Vector2d(2, 1) };
      waypoints[index] = Eigen::VectorXd::Constant(size, 1.0);
      for (double max_deviation : { 0.0, 0.1 })
      {
        EXPECT_THROW(Path(std::list<Eigen::VectorXd>(waypoints.begin(), waypoints.end()), max_deviation),  // NOLINT
                     std::invalid_argument)
            << size << " at " << index << ", " << max_deviation;
      }
    }
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
