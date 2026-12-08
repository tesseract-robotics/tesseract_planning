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

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <numeric>
#include <random>
#include <set>
#include <gtest/gtest.h>
#include <tesseract/time_parameterization/totg/time_optimal_trajectory_generation.h>
#include <tesseract/time_parameterization/totg/time_optimal_trajectory_generation_profiles.h>
#include <tesseract/time_parameterization/totg/cereal_serialization.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/common/serialization.h>
#include <tesseract/environment/environment.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/set_digital_instruction.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>
#include "totg_test_oracles.h"

using namespace tesseract::time_parameterization;
using namespace tesseract::command_language;

using tesseract::time_parameterization::totg::LimitScale;
using tesseract::time_parameterization::totg::Path;
using tesseract::time_parameterization::totg::PathData;
using tesseract::time_parameterization::totg::SegmentPosition;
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

  /**
   * @brief Run compute on the program with profile, or else the override profile, for the fixture's manipulator, with
   * each of move_profiles registered under its key
   */
  bool computeWithOverrideProfile(
      CompositeInstruction& program,
      TimeOptimalTrajectoryGenerationCompositeProfile::Ptr profile = nullptr,
      const std::map<std::string, TimeOptimalTrajectoryGenerationMoveProfile::ConstPtr>& move_profiles = {}) const;

  /** @brief Give move slow_move of the program the SLOW profile, and run compute with slowMoveProfiles() registered */
  bool computeWithSlowMove(CompositeInstruction& program, std::size_t slow_move) const;

  /** @brief Time positions through compute, expecting success, increasing times and motion within the limits */
  CompositeInstruction runWithinLimits(const std::vector<Eigen::VectorXd>& positions,
                                       const TimeOptimalTrajectoryGenerationCompositeProfile::Ptr& profile) const;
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
  EXPECT_DOUBLE_EQ(1924.5551569984393, trajectory.getDuration());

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
  EXPECT_DOUBLE_EQ(1919.5599138433865, trajectory.getDuration());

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

TEST_F(TimeOptimalTrajectoryGenerationUnit, coreRejectsAReversal)  // NOLINT
{
  // The second waypoint turns the path back towards the first
  std::list<Eigen::VectorXd> waypoints;
  Eigen::VectorXd waypoint(6);
  waypoint << 0, 0.7, -2.1, 0, -0.25, 0;
  waypoints.push_back(waypoint);
  waypoint << 0, 0, 0, 0, 0, 0;
  waypoints.push_back(waypoint);
  waypoint << 0, 0.70001, -2.1, 0, -0.25, 0;
  waypoints.push_back(waypoint);
  waypoint << 0, 0, 0, 0, 0, 0.1;
  waypoints.push_back(waypoint);

  const Path path(waypoints, 0.001);
  EXPECT_TRUE(path.hasReversal());
  EXPECT_FALSE(Trajectory(path, Eigen::VectorXd::Ones(6), Eigen::VectorXd::Ones(6), 0.001).isValid());
}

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
  profile->use_start_velocity = true;
  TimeOptimalTrajectoryGenerationCompositeProfile at_rest(*profile);
  at_rest.use_start_velocity = false;
  EXPECT_FALSE(*profile == at_rest);
  profile->use_end_velocity = true;
  TimeOptimalTrajectoryGenerationCompositeProfile ending_at_rest(*profile);
  ending_at_rest.use_end_velocity = false;
  EXPECT_FALSE(*profile == ending_at_rest);
  TimeOptimalTrajectoryGenerationCompositeProfile upsampled(*profile);
  upsampled.upsample_dt = 1e-7;
  EXPECT_FALSE(*profile == upsampled);
  TimeOptimalTrajectoryGenerationCompositeProfile counted(*profile);
  counted.upsample_num_waypoints = 7;
  EXPECT_FALSE(*profile == counted);
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile,
                                                   TimeOptimalTrajectoryGenerationCompositeProfile>(
      std::make_shared<TimeOptimalTrajectoryGenerationCompositeProfile>(upsampled), "totgUpsampleDt");
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile,
                                                   TimeOptimalTrajectoryGenerationCompositeProfile>(
      std::make_shared<TimeOptimalTrajectoryGenerationCompositeProfile>(counted), "totgUpsampleNumWaypoints");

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
  test_suite::expectAccelerationsWithinLimits(program, profile->acceleration_limits.col(1));

  // The second waypoint turns the path back, so the motion stops there
  EXPECT_TRUE(program[1].as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getVelocity().isZero(0.0));

  // Error
  std::string empty_name;
  EXPECT_ANY_THROW(TimeOptimalTrajectoryGeneration(std::move(empty_name)));  // NOLINT
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, moveProfileComparesAndSerializes)  // NOLINT
{
  const TimeOptimalTrajectoryGenerationMoveProfile defaults;
  EXPECT_DOUBLE_EQ(defaults.max_velocity_scaling_factor, 1.0);
  EXPECT_DOUBLE_EQ(defaults.max_acceleration_scaling_factor, 1.0);
  EXPECT_TRUE(defaults == TimeOptimalTrajectoryGenerationMoveProfile());
  EXPECT_FALSE(TimeOptimalTrajectoryGenerationMoveProfile(0.5, 1.0) == defaults);
  EXPECT_FALSE(TimeOptimalTrajectoryGenerationMoveProfile(1.0, 0.5) == defaults);
  EXPECT_TRUE(TimeOptimalTrajectoryGenerationMoveProfile(0.5, 1.0) != defaults);

  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile,
                                                   TimeOptimalTrajectoryGenerationMoveProfile>(
      std::make_shared<TimeOptimalTrajectoryGenerationMoveProfile>(0.5, 0.25), "totgMoveProfile");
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
  test_suite::expectAccelerationsWithinLimits(program, profile->acceleration_limits.col(1));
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

bool TimeOptimalTrajectoryGenerationUnit::computeWithOverrideProfile(
    CompositeInstruction& program,
    TimeOptimalTrajectoryGenerationCompositeProfile::Ptr profile,
    const std::map<std::string, TimeOptimalTrajectoryGenerationMoveProfile::ConstPtr>& move_profiles) const
{
  program.setManipulatorInfo(manip_);
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile ? std::move(profile) : createOverrideProfile());
  for (const auto& [key, move_profile] : move_profiles)
    profiles.addProfile(name_, key, move_profile);
  const TimeOptimalTrajectoryGeneration solver(name_);
  return solver.compute(program, *env_, profiles);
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

TEST_F(TimeOptimalTrajectoryGenerationUnit, minAngleChangeHasAFloor)  // NOLINT
{
  for (double min_angle_change :
       { 0.0, -0.001, 1e-6, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN() })
    expectComputeError([min_angle_change](auto& p) { p.min_angle_change = min_angle_change; }, "min angle change");

  auto profile = createOverrideProfile();
  profile->min_angle_change = 1e-5;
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
  test_suite::expectAccelerationsWithinLimits(program, Eigen::VectorXd::Ones(6));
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

namespace
{
/** @brief Expect the same bit patterns, so NaN results compare too */
void expectSameBits(const Eigen::VectorXd& actual, const Eigen::VectorXd& expected)
{
  ASSERT_EQ(actual.size(), expected.size());
  EXPECT_EQ(std::memcmp(actual.data(), expected.data(), sizeof(double) * static_cast<std::size_t>(actual.size())), 0)
      << actual.transpose() << " vs " << expected.transpose();
}

void expectSameBits(double actual, double expected)
{
  expectSameBits(Eigen::VectorXd::Constant(1, actual), Eigen::VectorXd::Constant(1, expected));
}

void expectSameBits(const PathData& actual, const PathData& expected)
{
  const auto fields = [](const PathData& d) {
    return (Eigen::VectorXd(6) << d.prev_path_pos, d.prev_path_vel, d.prev_time, d.path_pos, d.path_vel, d.time)
        .finished();
  };
  expectSameBits(fields(actual), fields(expected));
}

/** @brief Each value with its neighbouring doubles on both sides */
std::vector<double> withNeighbours(const std::vector<double>& values)
{
  std::vector<double> out;
  for (double v : values)
  {
    out.push_back(std::nextafter(v, -std::numeric_limits<double>::infinity()));
    out.push_back(v);
    out.push_back(std::nextafter(v, std::numeric_limits<double>::infinity()));
  }
  return out;
}

/** @brief Sort, then alternate between the smallest and the largest left, so every query jumps far forward or back */
std::vector<double> alternateEnds(std::vector<double> values)
{
  std::sort(values.begin(), values.end());
  std::vector<double> out;
  std::size_t lo = 0;
  std::size_t hi = values.size();
  while (lo < hi)
  {
    out.push_back(values[lo++]);
    if (lo < hi)
      out.push_back(values[--hi]);
  }
  return out;
}

/** @brief The path's ends, switching points and mapping points */
std::vector<double> pathBoundaries(const Path& path)
{
  std::vector<double> boundaries{ 0.0, path.getLength() };
  for (const auto& switching_point : path.getSwitchingPoints())
    boundaries.push_back(switching_point.first);
  boundaries.insert(boundaries.end(), path.getMapping().begin(), path.getMapping().end());
  return boundaries;
}

// The first three waypoints are collinear, so the path has no blend at the second, and two lines meet there
const std::list<Eigen::VectorXd> cursor_waypoints{ Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0),
                                                   Eigen::Vector3d(2, 0, 0), Eigen::Vector3d(2, 1, 0),
                                                   Eigen::Vector3d(2, 1, 1), Eigen::Vector3d(0, 0, 0) };
const Eigen::Vector3d cursor_max_velocity(1, 1, 1);
const Eigen::Vector3d cursor_max_acceleration(1, 2, 3);
}  // namespace

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathLookupsInAnyOrderMatchAFreshPath)  // NOLINT
{
  const Path path(cursor_waypoints, 0.1);
  for (double s : alternateEnds(withNeighbours(pathBoundaries(path))))
  {
    const Path fresh(cursor_waypoints, 0.1);
    expectSameBits(path.getConfig(s), fresh.getConfig(s));
    expectSameBits(path.getTangent(s), fresh.getTangent(s));
    expectSameBits(path.getCurvature(s), fresh.getCurvature(s));
    const SegmentPosition at = path.getSegmentPosition(s);
    Eigen::VectorXd tangent;
    at.segment->getTangent(at.s, tangent);
    expectSameBits(tangent, fresh.getTangent(s));
    Eigen::VectorXd curvature;
    at.segment->getCurvature(at.s, curvature);
    expectSameBits(curvature, fresh.getCurvature(s));
    EXPECT_EQ(at.segment->limit_scale_, fresh.getLimitScale(s));
  }

  // The lines that meet at the second waypoint, approached from below and from above
  for (double before : { 0.5, path.getLength() })
  {
    const Path fresh(cursor_waypoints, 0.1);
    path.getConfig(before);
    expectSameBits(path.getConfig(1.0), fresh.getConfig(1.0));
    expectSameBits(path.getTangent(1.0), fresh.getTangent(1.0));
  }

  // A NaN position finds the first segment
  path.getConfig(path.getLength());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  expectSameBits(path.getTangent(nan), Path(cursor_waypoints, 0.1).getTangent(nan));
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, outParameterAccessorsOverwriteStaleBuffers)  // NOLINT
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Path path(cursor_waypoints, 0.1);
  // Of the wrong size and NaN at first, then holding the previous query's result
  Eigen::VectorXd tangent = Eigen::VectorXd::Constant(7, nan);
  Eigen::VectorXd curvature = Eigen::VectorXd::Constant(7, nan);
  for (double s : alternateEnds(withNeighbours(pathBoundaries(path))))
  {
    path.getTangent(s, tangent);
    expectSameBits(tangent, path.getTangent(s));
    path.getCurvature(s, curvature);
    expectSameBits(curvature, path.getCurvature(s));
  }

  const Eigen::VectorXd start = Eigen::Vector3d(0.1, -2.0, 3.0);
  const Eigen::VectorXd end = Eigen::Vector3d(1.7, 0.4, -0.3);
  const Path line(std::list<Eigen::VectorXd>{ start, end }, 0.1);
  const Eigen::VectorXd expected_tangent = (end - start) / (end - start).norm();
  tangent = Eigen::VectorXd::Constant(2, nan);
  curvature = Eigen::VectorXd::Constant(2, nan);
  for (double s : alternateEnds(withNeighbours({ 0.0, 0.5 * line.getLength(), line.getLength() })))
  {
    line.getTangent(s, tangent);
    expectSameBits(tangent, expected_tangent);
    expectSameBits(tangent, line.getTangent(s));
    line.getCurvature(s, curvature);
    expectSameBits(curvature, Eigen::VectorXd::Zero(3));
    expectSameBits(curvature, line.getCurvature(s));
  }

  // The blend at a right angle leaves each line max_deviation * sin(pi / 4) / (1 - cos(pi / 4)) from the corner, less
  // than either half line, and its radius is that distance, as tan(pi / 4) is 1. At its middle the tangent bisects the
  // two lines, and the curvature points to the centre with magnitude 1 / radius
  const double max_deviation = 0.1;
  const double radius = max_deviation * std::sin(0.25 * M_PI) / (1.0 - std::cos(0.25 * M_PI));
  const Path corner(std::list<Eigen::VectorXd>{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) },
                    max_deviation);
  const double middle = (1.0 - radius) + (0.25 * M_PI * radius);
  tangent = Eigen::VectorXd::Constant(7, nan);
  curvature = Eigen::VectorXd::Constant(7, nan);
  corner.getTangent(middle, tangent);
  ASSERT_EQ(tangent.size(), 2);
  EXPECT_LT((tangent - Eigen::Vector2d(std::sqrt(0.5), std::sqrt(0.5))).norm(), 1e-12) << tangent.transpose();
  corner.getCurvature(middle, curvature);
  ASSERT_EQ(curvature.size(), 2);
  EXPECT_LT((curvature - Eigen::Vector2d(-std::sqrt(0.5), std::sqrt(0.5)) / radius).norm(), 1e-12)
      << curvature.transpose();
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, tangentAndCurvatureTogetherMatchTheSeparateLookups)  // NOLINT
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Eigen::VectorXd start = Eigen::Vector3d(0.1, -2.0, 3.0);
  const Eigen::VectorXd end = Eigen::Vector3d(1.7, 0.4, -0.3);
  const Path line(std::list<Eigen::VectorXd>{ start, end }, 0.1);
  const Path blended(cursor_waypoints, 0.1);
  for (const Path* path : { &line, &blended })
  {
    // Of the wrong size and NaN at first, then holding the previous query's result
    Eigen::VectorXd tangent = Eigen::VectorXd::Constant(7, nan);
    Eigen::VectorXd curvature = Eigen::VectorXd::Constant(7, nan);
    // The boundaries, and the points halfway between them, inside the lines and blends
    std::vector<double> positions = pathBoundaries(*path);
    std::sort(positions.begin(), positions.end());
    for (std::size_t i = positions.size() - 1; i > 0; --i)
      positions.push_back(0.5 * (positions[i - 1] + positions[i]));
    for (double s : alternateEnds(withNeighbours(positions)))
    {
      path->getTangentAndCurvature(s, tangent, curvature);
      expectSameBits(tangent, path->getTangent(s));
      expectSameBits(curvature, path->getCurvature(s));
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, trajectoryLookupsInAnyOrderMatchAFreshTrajectory)  // NOLINT
{
  const Path path(cursor_waypoints, 0.1);
  const Trajectory trajectory(path, cursor_max_velocity, cursor_max_acceleration);
  ASSERT_TRUE(trajectory.isValid());
  const double duration = trajectory.getDuration();

  // The step keys, read off the steps that samples land in
  std::vector<double> times{ 0.0, duration };
  std::vector<double> positions{ 0.0, path.getLength() };
  for (int i = 1; i < 40; ++i)
  {
    const PathData data = trajectory.getPathData(duration * i / 40.0);
    times.push_back(data.prev_time);
    positions.push_back(data.prev_path_pos);
  }
  for (double s : path.getMapping())
    positions.push_back(s);

  // Each lookup is compared with one in a copy of a trajectory never queried, so it starts from the first step
  const Trajectory unqueried(path, cursor_max_velocity, cursor_max_acceleration);
  for (double t : alternateEnds(withNeighbours(times)))
  {
    if (t < 0.0)
      continue;
    expectSameBits(trajectory.getPathData(t), Trajectory(unqueried).getPathData(t));
  }
  for (double s : alternateEnds(withNeighbours(positions)))
  {
    if (s < 0.0 || s > path.getLength())
      continue;
    expectSameBits(trajectory.getTime(s), Trajectory(unqueried).getTime(s));
  }

  // A NaN position matches no step
  trajectory.getTime(path.getLength() * 0.9);
  EXPECT_THROW(trajectory.getTime(std::numeric_limits<double>::quiet_NaN()), std::runtime_error);  // NOLINT

  // A failed lookup leaves the next one unaffected
  expectSameBits(trajectory.getTime(path.getLength() * 0.95), Trajectory(unqueried).getTime(path.getLength() * 0.95));
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, copiedTrajectoryLooksUpInItsOwnSteps)  // NOLINT
{
  const Path path(cursor_waypoints, 0.1);
  auto original = std::make_unique<Trajectory>(path, cursor_max_velocity, cursor_max_acceleration);
  ASSERT_TRUE(original->isValid());
  const double duration = original->getDuration();
  original->getPathData(0.5 * duration);
  original->getTime(0.5 * path.getLength());

  const Trajectory fresh(path, cursor_max_velocity, cursor_max_acceleration);
  const PathData expected_data = fresh.getPathData(0.75 * duration);
  const double expected_time = fresh.getTime(0.75 * path.getLength());

  // A copy that kept the original's cursors would read freed steps here, which only a sanitizer reliably reports
  const Trajectory copy(*original);
  original.reset();

  // Later than the original's last queries, so a lookup resumes rather than restarts
  expectSameBits(copy.getPathData(0.75 * duration), expected_data);
  expectSameBits(copy.getTime(0.75 * path.getLength()), expected_time);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, lookupsOutsideTheTrajectoryReadItsEnds)  // NOLINT
{
  const Path path(cursor_waypoints, 0.1);
  const Trajectory trajectory(path, cursor_max_velocity, cursor_max_acceleration);
  ASSERT_TRUE(trajectory.isValid());
  const double nan = std::numeric_limits<double>::quiet_NaN();

  // Before the start, on the first lookup and on one after a later time
  const auto expect_first_step = [](const PathData& data) {
    EXPECT_EQ(data.prev_time, 0.0);
    EXPECT_EQ(data.prev_path_pos, 0.0);
    EXPECT_TRUE(std::isfinite(data.path_pos));
  };
  expect_first_step(trajectory.getPathData(-0.1));
  trajectory.getPathData(0.5 * trajectory.getDuration());
  expect_first_step(trajectory.getPathData(-0.1));

  const PathData at_nan = trajectory.getPathData(nan);
  EXPECT_EQ(at_nan.prev_time, 0.0);
  EXPECT_TRUE(std::isnan(at_nan.path_pos));
  EXPECT_TRUE(std::isnan(at_nan.path_vel));

  // Outside the trajectory, the position and velocity are those at its ends
  const double duration = trajectory.getDuration();
  for (const auto& [outside, end] : { std::pair{ -0.1, 0.0 }, std::pair{ duration + 0.5, duration } })
  {
    const PathData at_outside = trajectory.getPathData(outside);
    const PathData at_end = trajectory.getPathData(end);
    EXPECT_EQ(at_outside.path_pos, at_end.path_pos) << outside;
    EXPECT_EQ(at_outside.path_vel, at_end.path_vel) << outside;
  }

  EXPECT_DEBUG_DEATH(EXPECT_EQ(trajectory.getTime(-1e-12), 0.0), "");  // NOLINT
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

// A temporary path's switching points come back as a copy, so that a loop over them outlives the path
static_assert(std::is_same_v<decltype(std::declval<Path>().getSwitchingPoints()), std::list<std::pair<double, bool>>>);
static_assert(std::is_same_v<decltype(std::declval<const Path&>().getSwitchingPoints()),
                             const std::list<std::pair<double, bool>>&>);
static_assert(std::is_same_v<decltype(std::declval<Path>().getSegmentEnds()), std::vector<double>>);
static_assert(std::is_same_v<decltype(std::declval<const Path&>().getSegmentEnds()), const std::vector<double>&>);

TEST_F(TimeOptimalTrajectoryGenerationUnit, segmentEndsAreTheDiscontinuities)  // NOLINT
{
  // Corners in three dimensions, whose blends add switching points inside them, and a collinear waypoint
  const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector3d(0, 0, 0),   Eigen::Vector3d(1, 0, 0),
                                              Eigen::Vector3d(1, 1, 0.5), Eigen::Vector3d(1, 2, 1),
                                              Eigen::Vector3d(0, 2, 2),   Eigen::Vector3d(0.5, 1, 1) };
  for (double max_deviation : { 0.0, 0.1 })
  {
    const Path path(waypoints, max_deviation);
    std::vector<double> discontinuities;
    for (const auto& [s, discontinuity] : path.getSwitchingPoints())
    {
      if (discontinuity)
        discontinuities.push_back(s);
    }
    const std::vector<double>& segment_ends = path.getSegmentEnds();
    EXPECT_EQ(segment_ends, discontinuities) << max_deviation;
    ASSERT_FALSE(segment_ends.empty()) << max_deviation;
    EXPECT_GT(segment_ends.front(), 0.0) << max_deviation;
    EXPECT_LT(segment_ends.back(), path.getLength()) << max_deviation;
    EXPECT_EQ(std::adjacent_find(segment_ends.begin(), segment_ends.end(), std::greater_equal<>()), segment_ends.end())
        << max_deviation;
    if (max_deviation > 0.0)
    {
      EXPECT_GT(path.getSwitchingPoints().size(), segment_ends.size());
    }

    const Path copy(path);  // NOLINT(performance-unnecessary-copy-initialization)
    EXPECT_EQ(copy.getSegmentEnds(), segment_ends) << max_deviation;
    EXPECT_EQ(Path(waypoints, max_deviation).getSegmentEnds(), segment_ends) << max_deviation;
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, getTimeInvertsGetPathData)  // NOLINT
{
  // Long enough to cruise, and too short to; the low acceleration rounds the first steps' 2 a d to zero next to the
  // start
  for (double length : { 10.0, 0.5 })
  {
    const Path path({ Eigen::Vector2d(0, 0), Eigen::Vector2d(length, 0) }, 0.1);
    const Trajectory trajectory(path, Eigen::Vector2d(1, 1), Eigen::Vector2d(0.25, 0.25));
    ASSERT_TRUE(trajectory.isValid());

    double t_prev = 0.0;
    for (int i = 1; i <= 200; ++i)
    {
      const double s = path.getLength() * i / 201.0;
      const double t = trajectory.getTime(s);
      ASSERT_TRUE(std::isfinite(t)) << "length " << length << " s " << s;
      EXPECT_GT(t, t_prev) << "length " << length << " s " << s;
      EXPECT_NEAR(trajectory.getPathData(t).path_pos, s, 1e-9) << "length " << length;
      t_prev = t;
    }

    const double t_first = trajectory.getTime(std::nextafter(0.0, 1.0));
    EXPECT_GE(t_first, 0.0);
    EXPECT_LT(t_first, 1e-100);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, cruiseWaypointsAreTimedAtTheCruiseVelocity)  // NOLINT
{
  CompositeInstruction program = createStraightTrajectory();
  ASSERT_TRUE(computeWithOverrideProfile(program));

  test_suite::expectTimesStrictlyIncreasing(program);
  test_suite::expectDisplacementsWithinLimits(program, Eigen::VectorXd::Ones(6));

  // Between two waypoints at the same velocity the motion cruises, so it takes the distance over that velocity
  const auto moves = program.flatten(moveFilter);
  int cruising{ 0 };
  for (std::size_t i = 1; i < moves.size(); ++i)
  {
    const auto& prev = moves[i - 1].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    const auto& curr = moves[i].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    const double v = curr.getVelocity()[0];
    if (!(v > 0.0) || std::abs(prev.getVelocity()[0] - v) > 1e-9)
      continue;
    ++cruising;
    EXPECT_NEAR(curr.getTime() - prev.getTime(), (curr.getPosition()[0] - prev.getPosition()[0]) / v, 1e-6)
        << "waypoints " << i - 1 << " to " << i;
  }
  EXPECT_GT(cruising, 0);
}

namespace
{
MoveInstruction joint1Move(double joint_1, double joint_2 = 0.0)
{
  StateWaypoint swp({ "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6" },
                    (Eigen::VectorXd(6) << joint_1, joint_2, 0, 0, 0, 0).finished());
  return MoveInstruction(swp, MoveInstructionType::FREESPACE);
}

CompositeInstruction joint1Program(const std::vector<double>& joint_1)
{
  CompositeInstruction program;
  for (double q : joint_1)
    program.push_back(joint1Move(q));
  return program;
}

std::vector<double> joint1Positions(const CompositeInstruction& program)
{
  std::vector<double> positions;
  for (const auto& move : program.flatten(moveFilter))
    positions.push_back(move.get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getPosition()[0]);
  return positions;
}

/** @brief Expect strictly increasing times, motion within the velocity limit, and rest at the last waypoint */
void expectTimedFromRestToRest(const CompositeInstruction& program)
{
  test_suite::expectTimesStrictlyIncreasing(program);
  test_suite::expectDisplacementsWithinLimits(program, Eigen::VectorXd::Ones(6));
  test_suite::expectAccelerationsWithinLimits(program, Eigen::VectorXd::Ones(6));
  const auto moves = program.flatten(moveFilter);
  const auto& last = moves.back().get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
  EXPECT_TRUE(last.getVelocity().isZero(0.0)) << last.getVelocity().transpose();
}
}  // namespace

TEST_F(TimeOptimalTrajectoryGenerationUnit, repeatedWaypointsLeaveTheOutput)  // NOLINT
{
  const auto run = [this](CompositeInstruction program) {
    EXPECT_TRUE(computeWithOverrideProfile(program));
    return program;
  };

  // A repeat inside the program goes; a final run keeps its last waypoint, the goal
  const std::vector<std::pair<std::vector<double>, std::vector<double>>> cases{
    { { 0, 0.5, 0.5, 1.0 }, { 0, 0.5, 1.0 } },
    { { 0, 1, 1.0005 }, { 0, 1.0005 } },
    // Moving the last point onto the goal can make it repeat the point before, which then goes
    { { 0, 0.01, 0.0111, 0.0102 }, { 0, 0.0102 } },
    // A motion within min_angle_change of the start is still timed
    { { 0, 0.0005, 0.0009 }, { 0, 0.0009 } },
    { { 0, 0.0011, 0.0003 }, { 0, 0.0003 } },
  };
  for (const auto& [input, expected] : cases)
  {
    const CompositeInstruction program = run(joint1Program(input));
    EXPECT_EQ(joint1Positions(program), expected);
    expectTimedFromRestToRest(program);
  }

  // Nothing moves: the first waypoint stays, at rest at time zero
  for (const std::vector<double>& input : { std::vector<double>{ 0, 0, 0 }, std::vector<double>{ 0, 0.0005, 0 } })
  {
    CompositeInstruction input_program = joint1Program(input);
    const boost::uuids::uuid first = input_program.front().getUUID();
    const CompositeInstruction program = run(input_program);
    ASSERT_EQ(joint1Positions(program), std::vector<double>{ 0 });
    EXPECT_EQ(program.front().getUUID(), first);
    const auto& swp = program.front().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    EXPECT_EQ(swp.getTime(), 0.0);
    EXPECT_TRUE(swp.getVelocity().isZero(0.0));
    EXPECT_TRUE(swp.getAcceleration().isZero(0.0));
  }

  // A repeat is one within min_angle_change in every joint
  CompositeInstruction program;
  program.push_back(joint1Move(0, 0));
  program.push_back(joint1Move(1, 0));
  program.push_back(joint1Move(1.0005, 0.002));
  EXPECT_EQ(joint1Positions(run(program)).size(), 3);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, repeatedWaypointsLeaveOtherInstructionsInPlace)  // NOLINT
{
  const auto run = [this](CompositeInstruction& program) {
    EXPECT_TRUE(computeWithOverrideProfile(program));
    expectTimedFromRestToRest(program);
  };

  // I/O after the run's first waypoint keeps it, so the I/O still follows the motion
  CompositeInstruction blocked = joint1Program({ 0, 1 });
  blocked.push_back(SetDigitalInstruction("io", 0, true));
  blocked.push_back(joint1Move(1.0005));
  run(blocked);
  ASSERT_EQ(blocked.size(), 3);
  EXPECT_TRUE(blocked[1].isMoveInstruction());
  EXPECT_FALSE(blocked[2].isMoveInstruction());
  EXPECT_EQ(joint1Positions(blocked), (std::vector<double>{ 0, 1 }));

  // I/O before the run is not crossed, so the goal is kept
  CompositeInstruction free;
  free.push_back(joint1Move(0));
  free.push_back(SetDigitalInstruction("io", 0, true));
  free.push_back(joint1Move(1));
  free.push_back(joint1Move(1.0005));
  run(free);
  ASSERT_EQ(free.size(), 3);
  EXPECT_FALSE(free[1].isMoveInstruction());
  EXPECT_EQ(joint1Positions(free), (std::vector<double>{ 0, 1.0005 }));

  // When nothing moves, I/O still follows the one waypoint kept
  CompositeInstruction still = joint1Program({ 0 });
  still.push_back(SetDigitalInstruction("io", 0, true));
  still.push_back(joint1Move(0));
  run(still);
  ASSERT_EQ(still.size(), 2);
  EXPECT_TRUE(still[0].isMoveInstruction());
  EXPECT_FALSE(still[1].isMoveInstruction());
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, repeatedWaypointsLeaveNestedComposites)  // NOLINT
{
  // The second composite only repeats the first's end, so it is left empty
  CompositeInstruction program;
  program.push_back(joint1Program({ 0, 1 }));
  program.push_back(joint1Program({ 1 }));
  program.push_back(joint1Program({ 2, 2.0005 }));
  ASSERT_TRUE(computeWithOverrideProfile(program));
  expectTimedFromRestToRest(program);

  ASSERT_EQ(program.size(), 3);
  EXPECT_EQ(joint1Positions(program[0].as<CompositeInstruction>()), (std::vector<double>{ 0, 1 }));
  EXPECT_TRUE(program[1].as<CompositeInstruction>().empty());
  EXPECT_EQ(joint1Positions(program[2].as<CompositeInstruction>()), (std::vector<double>{ 2.0005 }));

  // The goal is kept across composites
  CompositeInstruction split;
  split.push_back(joint1Program({ 0, 1 }));
  split.push_back(joint1Program({ 1.0005 }));
  ASSERT_TRUE(computeWithOverrideProfile(split));
  expectTimedFromRestToRest(split);
  EXPECT_EQ(joint1Positions(split[0].as<CompositeInstruction>()), (std::vector<double>{ 0 }));
  EXPECT_EQ(joint1Positions(split[1].as<CompositeInstruction>()), (std::vector<double>{ 1.0005 }));

  // ...unless I/O in between would then come ahead of the motion
  CompositeInstruction blocked;
  blocked.push_back(joint1Program({ 0, 1 }));
  CompositeInstruction tail;
  tail.push_back(SetDigitalInstruction("io", 0, true));
  tail.push_back(joint1Move(1.0005));
  blocked.push_back(tail);
  ASSERT_TRUE(computeWithOverrideProfile(blocked));
  expectTimedFromRestToRest(blocked);
  EXPECT_EQ(joint1Positions(blocked[0].as<CompositeInstruction>()), (std::vector<double>{ 0, 1 }));
  ASSERT_EQ(blocked[1].as<CompositeInstruction>().size(), 1);
  EXPECT_FALSE(blocked[1].as<CompositeInstruction>().front().isMoveInstruction());
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, assignDataEndsAtTheDuration)  // NOLINT
{
  const Path path({ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) }, 0.1);
  const Trajectory trajectory(path, Eigen::Vector2d(1, 1), Eigen::Vector2d(1, 1));
  ASSERT_TRUE(trajectory.isValid());

  CompositeInstruction program;
  for (const Eigen::Vector2d& q : { Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) })
    program.push_back(MoveInstruction(StateWaypoint({ "a", "b" }, q), MoveInstructionType::FREESPACE));
  auto flattened = program.flatten(moveFilter);
  InstructionsTrajectory waypoints(flattened);
  ASSERT_TRUE(trajectory.assignData(waypoints, { 0, 1, 2 }));

  const auto& last = program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
  expectSameBits(last.getTime(), trajectory.getDuration());
  EXPECT_TRUE(last.getVelocity().isZero(0.0));
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, assignDataWritesTheWaypointsJoints)  // NOLINT
{
  // A third joint, appended so that the path does not turn back, is timed but not written
  const Path path({ Eigen::Vector3d(0, 0, 1), Eigen::Vector3d(1, 0, 2), Eigen::Vector3d(0, 0, 3) }, 0.1);
  const Trajectory trajectory(path, Eigen::Vector3d::Ones(), Eigen::Vector3d::Ones());
  ASSERT_TRUE(trajectory.isValid());
  const auto states = trajectory.getPointStates();
  ASSERT_TRUE(states.has_value());

  CompositeInstruction program;
  for (const Eigen::Vector2d& q : { Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(0, 0) })
    program.push_back(MoveInstruction(StateWaypoint({ "a", "b" }, q), MoveInstructionType::FREESPACE));
  auto flattened = program.flatten(moveFilter);
  InstructionsTrajectory waypoints(flattened);
  ASSERT_TRUE(trajectory.assignData(waypoints, { 0, 1, 2 }));
  for (Eigen::Index i = 0; i < 3; ++i)
  {
    ASSERT_EQ(waypoints.getVelocity(i).size(), 2);
    ASSERT_EQ(waypoints.getAcceleration(i).size(), 2);
    EXPECT_EQ(waypoints.getVelocity(i), (*states)[static_cast<std::size_t>(i)].velocity.head(2));
    EXPECT_EQ(waypoints.getAcceleration(i), (*states)[static_cast<std::size_t>(i)].acceleration.head(2));
  }

  // The blended corner moves to the waypoints' joints of the blend's middle; the ends stay
  expectSameBits(waypoints.getPosition(0), Eigen::Vector2d(0, 0));
  EXPECT_EQ(waypoints.getPosition(1), path.getConfig(path.getMapping()[1]).head(2));
  EXPECT_FALSE(waypoints.getPosition(1).isApprox(Eigen::Vector2d(1, 0)));
  expectSameBits(waypoints.getPosition(2), Eigen::Vector2d(0, 0));

  // A path with fewer joints than the waypoints writes nothing
  const Path short_path({ Eigen::VectorXd::Zero(1), Eigen::VectorXd::Ones(1), Eigen::VectorXd::Constant(1, 2) }, 0.1);
  const Trajectory short_trajectory(short_path, Eigen::VectorXd::Ones(1), Eigen::VectorXd::Ones(1));
  ASSERT_TRUE(short_trajectory.isValid());
  const CompositeInstruction before = program;
  EXPECT_FALSE(short_trajectory.assignData(waypoints, { 0, 1, 2 }));
  EXPECT_EQ(program, before);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, hugeVelocityLimitsLeaveOnlyTheAccelerationLimits)  // NOLINT
{
  // A velocity limit far above what the acceleration limits allow does not bind, so the trajectory takes as long as
  // under a moderate one, also with the path scaled down so that its first blend lies below 0.1
  for (const double scale : { 1.0, 0.01 })
  {
    const Path path({ Eigen::Vector3d(0, 0, 0) * scale,
                      Eigen::Vector3d(1, 0.5, -0.3) * scale,
                      Eigen::Vector3d(1.4, -0.2, 0.6) * scale,
                      Eigen::Vector3d(0.5, 0.9, 1.2) * scale },
                    0.1 * scale);
    const Trajectory moderate(path, Eigen::VectorXd::Constant(3, 1e3), Eigen::VectorXd::Ones(3));
    ASSERT_TRUE(moderate.isValid()) << scale;
    const double duration = moderate.getDuration();
    for (const double limit : { 1e8, 1e300, std::numeric_limits<double>::max() })
    {
      const Trajectory trajectory(path, Eigen::VectorXd::Constant(3, limit), Eigen::VectorXd::Ones(3));
      EXPECT_TRUE(trajectory.isValid()) << scale << " " << limit;
      EXPECT_NEAR(trajectory.getDuration(), duration, 1e-9 * duration) << scale << " " << limit;
    }
  }
}

namespace
{
/** @brief Return each row of waypoints as a waypoint */
std::list<Eigen::VectorXd> asWaypoints(const Eigen::MatrixXd& waypoints)
{
  std::list<Eigen::VectorXd> list;
  for (Eigen::Index i = 0; i < waypoints.rows(); ++i)
    list.emplace_back(waypoints.row(i).transpose());
  return list;
}
}  // namespace

TEST_F(TimeOptimalTrajectoryGenerationUnit, backwardIntegrationJoinsOnlyWhereTheCurvesMeet)  // NOLINT
{
  // Random spread waypoints on which the backward pass runs parallel to the forward one at a lower velocity before
  // they meet
  Eigen::MatrixXd waypoints(20, 6);
  waypoints << 1.1213423098059754, -1.8270202485653966, -2.1115264439877963, -1.178873514726793, 2.9135461657166584,
      1.7323036160661867, -1.1454937611120264, -2.5032361045916769, 1.9364201984221188, 0.3267322496586893,
      1.4191849223443147, -2.4105806185316228, 1.3605620581907094, 0.095353218408931212, 0.77502715593802729,
      -0.70538392462050759, -1.9867113174244126, -2.3284962511470577, -1.3680341014163291, 2.6167991708821035,
      -1.7780856705029602, -1.4992164434709061, -1.8515878373920043, 2.266750287460356, -0.22115632306905625,
      0.87588399033494491, -1.778853099442514, -2.8566033866830502, -1.2597628722968797, -1.4219644067766404,
      -0.38431399455717374, -0.57086953194929724, 2.7135592918582105, 1.55180329251955, 2.099705867820608,
      2.8092408837593061, -1.9555497995594846, 0.45639667844460541, 1.5996155673720573, 0.79573041402864342,
      -0.57319681469746409, 1.3140653657649966, -1.4328977585036182, -2.3046038828311586, 2.3972112560408552,
      2.5643709507550057, -3.1178839565328684, 2.165761425910409, 2.7412005867968441, 2.4069363031799988,
      2.7238951157986273, -3.0500152421319044, 2.6947696937135657, 1.2755949334580954, -2.6586838440394382,
      -2.2769338080220241, 2.2731119440543219, 1.6680595092481609, 1.144903273721982, 0.18195354245145889,
      2.2361880377707575, 3.0346906129403139, -1.2191869931382406, 1.0440635543862449, 1.6382321489391569,
      0.26426931181037361, -0.56762994425974012, 2.638488029667553, 1.3564924426803704, -3.1041618976431797,
      0.10578888414066892, -1.005679041362, -1.9660630456170782, 1.3119306511643707, 1.8921762155611801,
      -0.85079774110918416, -0.23490887970475213, -0.90347848041846501, -1.0758990383236249, -3.0638961559257445,
      2.4371079401331173, 3.1407333369838697, -0.46904770306857546, 1.5975395924379059, 2.1924629271808569,
      -2.2450722537625505, -0.68916516839495523, 0.04959141294594268, 1.7169495976988696, -1.7063518749754301,
      -0.93573365511926376, -0.49253317882523445, -2.9432504694152, 1.0751370141946628, 2.9871609033520206,
      -1.844694597511261, -0.72538316656880664, -1.8513933335242994, -2.399441867032523, -0.10726072392947683,
      -1.2930704723638751, 0.043058849081623024, -0.91942226932579663, -0.32295373638974634, -0.12970006456214189,
      -2.3737669805606312, -0.45953216371983979, 1.7498226442590368, 2.854811095393897, 0.63022076324725063,
      -2.4413404941013908, -1.9069195720802634, -0.056998551518364783, 1.5117766679736366, -1.4064216607332223,
      -2.003255255516128, -1.0408974916472498, 2.0136190117802908, 1.6775733291861927, -0.10968078958787987;
  Eigen::VectorXd max_velocity(6);
  max_velocity << 1.0882213037012505, 0.79924855376902015, 0.72776121821854389, 1.224873844212915, 1.4939258653889675,
      0.76866658201779936;
  Eigen::VectorXd max_acceleration(6);
  max_acceleration << 1.2228100229153809, 1.7253687545527456, 0.94640508866629269, 0.86390107576955011,
      1.183816859093048, 0.84991742129126979;

  const Path path(asWaypoints(waypoints), 0.1);
  const Trajectory trajectory(path, max_velocity, max_acceleration);
  ASSERT_TRUE(trajectory.isValid());

  // No step in the reported velocity is larger than the acceleration limit allows
  const double h = 1e-3;
  Eigen::VectorXd v_prev = trajectory.getVelocity(trajectory.getPathData(0.0));
  double worst{ 0 };
  for (int i = 1; i * h <= trajectory.getDuration(); ++i)
  {
    const double t = i * h;
    const Eigen::VectorXd v = trajectory.getVelocity(trajectory.getPathData(t));
    worst = std::max(worst, ((v - v_prev) / h).cwiseAbs().cwiseQuotient(max_acceleration).maxCoeff());
    v_prev = v;
  }
  EXPECT_LT(worst, 1.1);
}

namespace
{
/**
 * @brief The worst exact joint acceleration T(s) s'' + K(s) s'^2 inside any integration step, divided by the limit
 * there, max_acceleration scaled by the path's local acceleration factor
 * @details Recovers the steps from lookups at a probe interval well below time_step and at the time of every segment
 * end, so it reads every step longer than the probe interval and every step that starts on a segment end; a step it
 * does not read counts as part of the step before. Each step's s'' is the path acceleration a lookup inside it reports.
 */
double worstAccelerationInSteps(const Path& path,
                                const Trajectory& trajectory,
                                const Eigen::VectorXd& max_acceleration,
                                double time_step)
{
  struct Step
  {
    double t, s, v, sdd;
  };
  const double probe = 2e-3 * time_step;
  std::vector<double> times;
  for (int k = 0; k * probe < trajectory.getDuration(); ++k)
    times.push_back(k * probe);
  for (const auto& [s, discontinuity] : path.getSwitchingPoints())
  {
    if (discontinuity)
      times.push_back(trajectory.getTime(s));
  }
  std::sort(times.begin(), times.end());

  std::vector<Step> steps;
  for (const double time : times)
  {
    const PathData data = trajectory.getPathData(time);
    if (steps.empty() || data.prev_time > steps.back().t)
      steps.push_back({ data.prev_time, data.prev_path_pos, data.prev_path_vel, data.path_acc });
  }
  steps.push_back({ trajectory.getDuration(), path.getLength(), 0.0, 0.0 });

  double worst{ 0 };
  for (std::size_t i = 0; i + 1 < steps.size(); ++i)
  {
    const double dt = steps[i + 1].t - steps[i].t;
    const double ds = steps[i + 1].s - steps[i].s;
    const double sdd = steps[i].sdd;
    for (int f = 0; f <= 8; ++f)
    {
      const double fraction = std::clamp(f / 8.0, 1e-9, 1.0 - 1e-9);
      const double s = steps[i].s + (fraction * ds);
      const double v = steps[i].v + (fraction * dt * sdd);
      const Eigen::VectorXd a = path.getTangent(s) * sdd + path.getCurvature(s) * v * v;
      const Eigen::VectorXd limit = max_acceleration * path.getLimitScale(s).acceleration;
      worst = std::max(worst, a.cwiseAbs().cwiseQuotient(limit).maxCoeff());
    }
  }
  return worst;
}

/** @brief A program for the trajectory: waypoints, joint limits and the path's blend deviation */
struct Program
{
  Eigen::MatrixXd waypoints;
  Eigen::VectorXd max_velocity;
  Eigen::VectorXd max_acceleration;
  double max_deviation{ 0.1 };
};

/**
 * @brief Expect each program's trajectory to be valid and within 1.05 times its acceleration limits in every step
 * worstAccelerationInSteps reads
 */
void expectValidWithinAccelerationLimits(const std::vector<Program>& programs)
{
  for (std::size_t i = 0; i < programs.size(); ++i)
  {
    const Path path(asWaypoints(programs[i].waypoints), programs[i].max_deviation);
    const Trajectory trajectory(path, programs[i].max_velocity, programs[i].max_acceleration);
    ASSERT_TRUE(trajectory.isValid()) << i;
    EXPECT_LT(worstAccelerationInSteps(path, trajectory, programs[i].max_acceleration, 0.001), 1.05) << i;
  }
}
}  // namespace

TEST_F(TimeOptimalTrajectoryGenerationUnit, oracleSeesStepsShorterThanItsProbe)  // NOLINT
{
  // Random waypoints whose backward pass leaves a step far shorter than the probe interval just past a segment end; the
  // step before the segment end must not be read as running through it
  Eigen::MatrixXd waypoints(8, 2);
  waypoints << 0, 0, -0.176119713544198, -0.20031559885044814, -0.046631520136203919, -0.041343871122313108,
      0.019411546563892185, -0.17708365694215622, 0.22728702534603976, -0.40259585479846488, -0.0079510516563511269,
      -0.4137084739700741, 0.21996774703319211, -0.17390520169481838, 0.12036032791565769, -0.0019351942584231729;
  const Eigen::Vector2d max_velocity(1.2175502724736449, 1.2590156261940286);
  const Eigen::Vector2d max_acceleration(1.002359687432639, 1.0122142027701839);
  const Path path(asWaypoints(waypoints), 0.1);
  const Trajectory trajectory(path, max_velocity, max_acceleration);
  ASSERT_TRUE(trajectory.isValid());
  EXPECT_LT(worstAccelerationInSteps(path, trajectory, max_acceleration, 0.001), 1.05);

  // Here the step past a segment end lasts 3 ns, too short for its path acceleration to survive being recomputed from
  // its ends
  Eigen::MatrixXd short_waypoints(8, 2);
  short_waypoints << 0, 0, 0.016416837081117297, 0.13461925409342346, -0.085534180333223908, -0.13897988190344507,
      0.29522232515326269, 0.2369164583910488, 0.290656387194351, -0.11255336092311641, 0.68863118023381664,
      -0.032160966082920683, 0.40796973716025769, -0.22329837688145235, 0.630567305955958, 0.11031815883835408;
  const Eigen::Vector2d short_max_velocity(0.58580709609183068, 0.59637654330688927);
  const Eigen::Vector2d short_max_acceleration(1.1983100583727073, 1.3472989258683548);
  const Path short_path(asWaypoints(short_waypoints), 0.1);
  const Trajectory short_trajectory(short_path, short_max_velocity, short_max_acceleration);
  ASSERT_TRUE(short_trajectory.isValid());
  EXPECT_LT(worstAccelerationInSteps(short_path, short_trajectory, short_max_acceleration, 0.001), 1.05);
}

namespace
{
/** @brief Dense random waypoints, whose backward pass decelerates from lines into blends */
std::list<Eigen::VectorXd> denseRandomWaypoints()
{
  Eigen::MatrixXd waypoints(17, 6);
  waypoints << -0.65579606047800976, 1.6305341103863198, 0.88375613919118434, 1.3792520549974243, 1.7297410090512955,
      0.49512407542683956, -0.64119901666227186, 1.6171914013989865, 0.88087381761232797, 1.373922123016432,
      1.7322346799208579, 0.49661933108330031, -0.62846303314618301, 1.6043420662099721, 0.88337914954116203,
      1.3659640475914243, 1.7467055010530308, 0.48624214889569922, -0.62674036993575144, 1.5902582854829386,
      0.88939754148485806, 1.3735005545326844, 1.7562925309373523, 0.50485352857185495, -0.62790049349228894,
      1.5899317389336214, 0.88357651861160258, 1.3541639371062943, 1.7638962782998822, 0.52365205819066363,
      -0.62230409257841468, 1.5710729818676559, 0.90100805426902197, 1.3374934735558532, 1.7526912796796321,
      0.53914844988344968, -0.62036092706377577, 1.5704705181362941, 0.89267366807771853, 1.3367129393389077,
      1.7404099866802252, 0.52827886967159676, -0.629175976179559, 1.5604246662952908, 0.88072285814687479,
      1.328817460482524, 1.7547908940320118, 0.52237968327292916, -0.61769069575602742, 1.5496255033077242,
      0.86241156413931175, 1.3353013049389177, 1.7745271002221175, 0.52816798281456512, -0.6292428489010391,
      1.5331990750473943, 0.87150836396966769, 1.3222487345524307, 1.7854025044701614, 0.51124295647672846,
      -0.64062901316444643, 1.5178383253400425, 0.85376323612123861, 1.3276177453455889, 1.792132509368207,
      0.51217561637122655, -0.64487808431708737, 1.4998035041951547, 0.85853576990716163, 1.310636852061787,
      1.7975128238223164, 0.5208116143878917, -0.65437034658230919, 1.4992395874462705, 0.86914992842342953,
      1.3015772651362238, 1.7938840767297486, 0.51670620752799978, -0.65414527312580628, 1.5171831264698663,
      0.88127619123390699, 1.2965729109513411, 1.792054540624221, 0.52693620830256582, -0.66551281452830213,
      1.5332401926037307, 0.89455470417305916, 1.312521809471616, 1.7844037148605607, 0.52446100892156,
      -0.66622953226728421, 1.5432965727050212, 0.89346645327788454, 1.2935351176906522, 1.7670554413385506,
      0.50847057964665465, -0.67351162523156705, 1.5487164714846922, 0.89654305428978187, 1.3077168078161017,
      1.7550246475502032, 0.49900248878812331;
  return asWaypoints(waypoints);
}

/** @brief Expect the same duration, and the same bits in every point state's time, velocity and acceleration */
void expectSameStates(const Trajectory& actual, const Trajectory& expected)
{
  expectSameBits(actual.getDuration(), expected.getDuration());
  const auto actual_states = actual.getPointStates();
  const auto expected_states = expected.getPointStates();
  if (!actual_states.has_value() || !expected_states.has_value())
    GTEST_FAIL() << "a valid trajectory has point states";
  ASSERT_EQ(actual_states->size(), expected_states->size());
  for (std::size_t j = 0; j < expected_states->size(); ++j)
  {
    expectSameBits((*actual_states)[j].time, (*expected_states)[j].time);
    expectSameBits((*actual_states)[j].velocity, (*expected_states)[j].velocity);
    expectSameBits((*actual_states)[j].acceleration, (*expected_states)[j].acceleration);
  }
}
}  // namespace

TEST_F(TimeOptimalTrajectoryGenerationUnit, uniformScalesMatchScaledLimits)  // NOLINT
{
  const std::list<Eigen::VectorXd> waypoints = denseRandomWaypoints();
  Eigen::VectorXd v(6);
  v << 0.9, 1.3, 0.7, 1.1, 1.7, 0.6;
  Eigen::VectorXd a(6);
  a << 1.2, 0.8, 1.5, 0.9, 1.1, 1.4;
  // Factors that are not powers of two, so that multiplying before or after dividing by the tangent differs in
  // rounding, and unit factors, which match a path without factors
  for (const LimitScale scale : { LimitScale{ 0.3, 0.7 }, LimitScale{ 1.0, 1.0 } })
  {
    SCOPED_TRACE("factors " + std::to_string(scale.velocity) + " " + std::to_string(scale.acceleration));
    const Trajectory scaled_limits(Path(waypoints, 0.1), v * scale.velocity, a * scale.acceleration);
    const Trajectory scaled_path(Path(waypoints, 0.1, std::vector<LimitScale>(waypoints.size(), scale)), v, a);
    ASSERT_TRUE(scaled_limits.isValid() && scaled_path.isValid());
    expectSameStates(scaled_path, scaled_limits);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, integrationStepsKeepTheAccelerationLimit)  // NOLINT
{
  // Dense random waypoints, whose backward pass decelerates from lines into blends
  const std::list<Eigen::VectorXd> waypoints = denseRandomWaypoints();
  Eigen::VectorXd max_velocity(6);
  max_velocity << 0.7483295128489762, 1.2746354603674193, 1.8479081329738245, 1.1446014158050404, 1.7600521322113427,
      0.77593825559627749;
  Eigen::VectorXd max_acceleration(6);
  max_acceleration << 0.89230822956140776, 1.5009400983009549, 0.82768002176751199, 1.2866478274695268,
      1.2981213905675786, 0.5019603210569894;

  const Path path(waypoints, 0.1);
  const Trajectory trajectory(path, max_velocity, max_acceleration);
  ASSERT_TRUE(trajectory.isValid());

  const double worst = worstAccelerationInSteps(path, trajectory, max_acceleration, 0.001);

  // Euler integration at a 1 ms step overshoots by a few percent
  EXPECT_LT(worst, 1.05);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, integrationStepsKeepTheAccelerationLimitAtAShortTimeStep)  // NOLINT
{
  // Dense random waypoints at a 0.1 ms step, where the steps the backward pass joins on are about a micrometre long
  Eigen::MatrixXd waypoints(13, 6);
  waypoints << -1.455322847590911, 0.50525778821539047, 0.23264999276890228, 1.7714755634773203, 1.566289489071391,
      0.82108015937536061, -1.468114301895409, 0.49170694322841291, 0.22116046409975954, 1.7628267471880603,
      1.5820015112149644, 0.83459527551800883, -1.4716180204294467, 0.50757648081553242, 0.20188162559545372,
      1.7670009027569999, 1.6008960783385933, 0.83939118947661706, -1.4592272893992455, 0.52318032747455889,
      0.18959011492151157, 1.7806688467783947, 1.5915172298896336, 0.82177647961391886, -1.4636813589794251,
      0.50991192956984965, 0.1935269385267292, 1.7734962475037777, 1.5746876963475285, 0.8173578919593778,
      -1.4594245963457617, 0.5049869411472484, 0.17751435435067348, 1.7745279555664284, 1.5574768684678866,
      0.81731855387076469, -1.4692812871564962, 0.49080640190413993, 0.18031005624290389, 1.7724429968276021,
      1.5431081714569619, 0.83288273995660933, -1.4598782937288273, 0.4859333595387953, 0.20023724108557328,
      1.7647034291342314, 1.535783814313459, 0.84373772096290256, -1.4686913194060287, 0.48477696353371807,
      0.21884981592511923, 1.7458557273130624, 1.5243135837157367, 0.84648736829216165, -1.472888820857402,
      0.46645995554245673, 0.21683995536191505, 1.7522652816591384, 1.54139045824504, 0.84422853567769185,
      -1.4552847342368953, 0.44968902303028507, 0.21720948587840014, 1.7444579651770713, 1.5305134029524148,
      0.83633402162290271, -1.460711981323632, 0.44156783940585165, 0.2003089737269331, 1.7425862022902827,
      1.5267279149743942, 0.81947340745943176, -1.4507153504568644, 0.45395177470007941, 0.20629195753247764,
      1.750087124143739, 1.5210892313763111, 0.80810405429539156;
  Eigen::VectorXd max_velocity(6);
  max_velocity << 1.8897585866447471, 0.55774425781799186, 0.95906699437263798, 0.60132892891696166, 1.281202330663112,
      1.9243510379229172;
  Eigen::VectorXd max_acceleration(6);
  max_acceleration << 0.97079115837935548, 1.3194753024447889, 0.78470208935848373, 1.0849480333274344,
      1.1733674956226832, 0.72072924811328787;

  const Path path(asWaypoints(waypoints), 0.1);
  const Trajectory trajectory(path, max_velocity, max_acceleration, 1e-4);
  ASSERT_TRUE(trajectory.isValid());
  // The Euler integration's overshoot shrinks with the step
  EXPECT_LT(worstAccelerationInSteps(path, trajectory, max_acceleration, 1e-4), 1.01);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, slowStopsKeepTheAccelerationLimit)  // NOLINT
{
  // So slow that the stop's last steps are shorter than the core's position tolerance; how the stop falls on the
  // step grid depends on the length
  const Eigen::Vector2d direction = Eigen::Vector2d(3, 1).normalized();
  for (const double length : { 0.05, 0.1, 0.316, 1.0 })
  {
    for (const auto& [velocity, acceleration] : { std::pair{ 0.0015, 0.1 }, std::pair{ 0.0026, 1.3 } })
    {
      const Path path({ Eigen::Vector2d::Zero(), Eigen::Vector2d(length * direction) }, 0.1);
      const Eigen::Vector2d max_acceleration = Eigen::Vector2d::Constant(acceleration);
      const Trajectory trajectory(path, Eigen::Vector2d::Constant(velocity), max_acceleration);
      ASSERT_TRUE(trajectory.isValid()) << length << " " << velocity;
      double worst{ 0 };
      for (int k = 0; k * 1e-4 < trajectory.getDuration(); ++k)
        worst = std::max(worst, trajectory.getAcceleration(trajectory.getPathData(k * 1e-4)).cwiseAbs().maxCoeff());
      worst = std::max(
          worst, trajectory.getAcceleration(trajectory.getPathData(trajectory.getDuration())).cwiseAbs().maxCoeff());
      EXPECT_LE(worst, acceleration * (1.0 + 1e-6)) << length << " " << velocity;
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, slowMotionEndsWithinTheAccelerationLimits)  // NOLINT
{
  // The URDF limits, scaled down to a crawl
  auto profile = std::make_shared<TimeOptimalTrajectoryGenerationCompositeProfile>();
  profile->max_velocity_scaling_factor = 0.001;
  CompositeInstruction program;
  program.setManipulatorInfo(manip_);
  program.push_back(joint1Move(0, 0));
  program.push_back(joint1Move(0.3, 0.1));

  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
  ASSERT_TRUE(TimeOptimalTrajectoryGeneration(name_).compute(program, *env_, profiles));
  test_suite::expectAccelerationsWithinLimits(
      program, env_->getJointGroup(manip_.manipulator)->getLimits().acceleration_limits.col(1));
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, backwardPassMeetsTheForwardPassPastItsEnd)  // NOLINT
{
  // The forward pass stops just short of the limit curve, and the backward pass from the next switching point meets
  // its line in that gap: past the forward pass's last step, and here past the backward pass's own start too
  const Path corner({ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) }, 0.1);
  const Trajectory corner_trajectory(corner, Eigen::Vector2d::Constant(0.4913476), Eigen::Vector2d::Ones());
  ASSERT_TRUE(corner_trajectory.isValid());
  EXPECT_LT(worstAccelerationInSteps(corner, corner_trajectory, Eigen::Vector2d::Ones(), 0.001), 1.05);

  Eigen::MatrixXd waypoints(12, 6);
  waypoints << -1.4081554911517529, -1.8043029710580933, 0.91977775831180519, 0.79130680885445914, 0.56739349488577195,
      -1.0513272140246777, -1.4078990700666134, -1.8052591319171054, 0.92069733244027718, 0.79195461539826928,
      0.56813864550675219, -1.0516678791310725, -1.4079810688644787, -1.8051215829482243, 0.91976933280897455,
      0.79250200168584339, 0.56792268237523069, -1.0502433208001487, -1.4078162224064195, -1.8048041826540628,
      0.9199442547658897, 0.79286677339688838, 0.56704483385039872, -1.0501270261026985, -1.4077181133417265,
      -1.8035636381569178, 0.91873093440957909, 0.79427089068349899, 0.56556687297402819, -1.0494742221189644,
      -1.4077872127459414, -1.8043505779996694, 0.91777000492435412, 0.79460580649355661, 0.56479976908039464,
      -1.0494285692615297, -1.4092114720337137, -1.8032311412075346, 0.91674293269325824, 0.79536026145733929,
      0.56612809090020011, -1.0501839333563214, -1.4102208843809108, -1.8017712521327274, 0.91637376953969163,
      0.79584596158853171, 0.56738154846407374, -1.0512447134306266, -1.4110741375998486, -1.8019143725218374,
      0.91545801999896137, 0.79654509082884473, 0.56593025861744239, -1.0506958573024314, -1.4100624297029938,
      -1.8032753213112978, 0.91476026739528493, 0.79745594889596771, 0.56511518737768185, -1.051821035215176,
      -1.4110604978080736, -1.8045544481358804, 0.91507785375039907, 0.79844194297576243, 0.56650703545317704,
      -1.0527401622652839, -1.4101478071303422, -1.8034857222221989, 0.91553566879852244, 0.79988422322767483,
      0.56532780435690577, -1.0528973816009179;
  Eigen::VectorXd max_velocity(6);
  max_velocity << 1.3551854663497644, 0.89581542174147022, 1.8133583493077112, 0.62636411627240562, 0.64084573254981514,
      1.2094044284346199;
  Eigen::VectorXd max_acceleration(6);
  max_acceleration << 0.64306331237214454, 0.84418233362658501, 1.236686502320351, 0.65925237480723775,
      1.532753762121885, 1.3764998609414565;
  const Path path(asWaypoints(waypoints), 0.1);
  const Trajectory trajectory(path, max_velocity, max_acceleration);
  ASSERT_TRUE(trajectory.isValid());

  // The Euler integration overshoots by up to 7% where this path's deceleration limit changes fast before a segment end
  EXPECT_LT(worstAccelerationInSteps(path, trajectory, max_acceleration, 0.001), 1.1);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, backwardPassMeetsTheForwardPassWithinItsSegment)  // NOLINT
{
  // Random waypoints whose forward pass ends on a segment end, at a switching point, and whose backward pass from the
  // next switching point meets the line of the forward pass's last step just past that end. The line does not hold
  // past the segment end, where the feasible acceleration jumps, so the passes join where their steps cross
  Eigen::MatrixXd waypoints(3, 2);
  waypoints << 0, 0, -0.005466473965423926, 0.011238042683789242, -0.005468985662769015, 0.011235226345422393;
  const Eigen::Vector2d max_velocity(0.81964485923939512, 2.6065515523468634);
  const Eigen::Vector2d max_acceleration(0.45870671270054414, 0.2559942213499049);
  expectValidWithinAccelerationLimits({ { waypoints, max_velocity, max_acceleration, 0.01 } });
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, reportedAccelerationsFollowTheProfile)  // NOLINT
{
  // Dense random waypoints; sampled every millisecond, many samples land within rounding of an integration step's start
  Eigen::MatrixXd waypoints(11, 6);
  waypoints << 1.1527481255201792, 2.4778545783982735, 0.39805022606117779, 0.30752038635737333, -1.2468101667282403,
      0.30785189430654714, 1.1464036611492012, 2.4909805068210518, 0.41097238462529373, 0.30924966160534401,
      -1.2581055239522116, 0.3001943293424339, 1.1367663646321557, 2.4739886282915426, 0.42008499996441989,
      0.31984134436365175, -1.2744913717179533, 0.28417343570792553, 1.124437429231131, 2.4605596305985098,
      0.42602274226660991, 0.33759919631686841, -1.2570365212201005, 0.30394649940247054, 1.1052077531021138,
      2.4782218830875906, 0.43031578658094083, 0.34390091022355207, -1.2654336237048578, 0.28807540332793091,
      1.0963362296304924, 2.4750262390834967, 0.42174875766997955, 0.34325305855541954, -1.2797754253280167,
      0.28088909715921612, 1.0954643803658908, 2.4726033213113423, 0.42577793650601276, 0.33717512675686767,
      -1.2790226923964845, 0.2646151257032579, 1.0997053306623745, 2.4728585182303013, 0.43212708979127867,
      0.32348833490549106, -1.2646388057955611, 0.27660279535650384, 1.1011512108892363, 2.4610899896317036,
      0.44847706169685647, 0.32012336723525353, -1.2540057829150661, 0.25786654794921854, 1.0828371415913773,
      2.4649827948660641, 0.45600193514513571, 0.31204750228887757, -1.2500617418293454, 0.27237147889151458,
      1.0704178445375758, 2.464737883383437, 0.43770942350636166, 0.31879310559672758, -1.247759098197426,
      0.28010624561612885;
  Eigen::VectorXd max_velocity(6);
  max_velocity << 1.1555103964761071, 1.1930992499937916, 1.1613936958961411, 1.0114525775956422, 1.9610162098264725,
      1.4527014311498441;
  Eigen::VectorXd max_acceleration(6);
  max_acceleration << 1.1238693172413976, 1.803423252441716, 1.1706228638524405, 0.51805638339175875, 1.916070845494902,
      1.9068486895287216;

  const Path path(asWaypoints(waypoints), 0.1);
  const Trajectory trajectory(path, max_velocity, max_acceleration);
  ASSERT_TRUE(trajectory.isValid());

  double worst{ 0 };
  for (int i = 0; i * 1e-3 <= trajectory.getDuration(); ++i)
  {
    const PathData data = trajectory.getPathData(i * 1e-3);
    worst = std::max(worst, trajectory.getAcceleration(data).cwiseAbs().cwiseQuotient(max_acceleration).maxCoeff());
  }
  EXPECT_LT(worst, 1.05);

  // The motion starts at rest, accelerating
  const PathData start = trajectory.getPathData(0.0);
  EXPECT_TRUE(trajectory.getVelocity(start).isZero(0.0));
  const double h = 1e-6;
  const Eigen::VectorXd difference = trajectory.getVelocity(trajectory.getPathData(h)) / h;
  EXPECT_TRUE(trajectory.getAcceleration(start).isApprox(difference, 1e-4))
      << trajectory.getAcceleration(start).transpose() << " vs " << difference.transpose();
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, velocitySwitchingPointOnAJoinStaysWithinTheLimits)  // NOLINT
{
  // Random waypoints whose velocity limit curve, where a blend meets the next line, turns from one the minimum path
  // acceleration leaves upwards to one it can follow: the minimum path acceleration on the curve jumps there with the
  // curvature, and the backward pass from that segment end decelerates as the blend before it allows
  std::vector<Program> programs(3);
  programs[0].waypoints.resize(7, 2);
  programs[0].waypoints << 0, 0, 0.29428334736515599, -0.35315263317889606, 0.34835634045971203, -0.51635186259901023,
      0.56852768786685037, -0.76946672210982736, 0.17625901701341046, -0.75313661230659645, -0.19214423966219435,
      -0.64235633535298198, -0.55502064599692802, -0.86872333675114621;
  programs[0].max_velocity = Eigen::Vector2d(1.0937091183373893, 0.57891222626981087);
  programs[0].max_acceleration = Eigen::Vector2d(0.56940870124877896, 1.0960261648357332);
  programs[1].waypoints.resize(5, 2);
  programs[1].waypoints << 0, 0, 0.22982497570004368, -0.25605961761744189, 0.46211116347802172, -0.31800369412291296,
      0.74777775137350244, -0.63097130104818433, 0.41506127239760082, -0.28478654970924322;
  programs[1].max_velocity = Eigen::Vector2d(0.50994218328608065, 1.3342173528806756);
  programs[1].max_acceleration = Eigen::Vector2d(0.89625919121808617, 0.50998993920198776);
  programs[2].waypoints.resize(8, 2);
  programs[2].waypoints << 0, 0, -0.3728494112567563, -0.37801905946694664, -0.73485861126190732, -0.5211173291630985,
      -1.048402160991039, -0.7532533723851218, -1.1659661959529048, -0.69216688424907458, -0.78357258119920881,
      -0.66011964389477407, -1.142407634845767, -0.47204006820036126, -0.95261448477664312, -0.68239219595048517;
  programs[2].max_velocity = Eigen::Vector2d(0.8344060570542956, 1.3707099975236372);
  programs[2].max_acceleration = Eigen::Vector2d(1.1320460140560789, 0.51697951466555925);
  expectValidWithinAccelerationLimits(programs);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, velocitySwitchingPointNearAJoinStaysWithinTheLimits)  // NOLINT
{
  // Random waypoints with a velocity limit scaled so that, on a blend, the slope of the minimum-acceleration trajectory
  // falls to the velocity limit curve's 3e-7 before the blend meets the next line: a switching point within the
  // search's accuracy of the segment end
  Eigen::MatrixXd waypoints(6, 2);
  waypoints << 0, 0, -0.31649758464349331, -0.23679879905245393, -0.49993263501901675, -0.406499619179987,
      -0.8353866630749881, -0.60777940741774839, -0.72056521077334457, -0.98436933054221687, -0.60779584950852084,
      -0.99771276713144208;
  const Eigen::Vector2d max_velocity(0.86575111890115708, 0.66015347993536211);
  const Eigen::Vector2d max_acceleration(1.3209732291170391, 0.98389769336924671);
  expectValidWithinAccelerationLimits({ { waypoints, max_velocity, max_acceleration, 0.1 } });
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, backwardPassFollowsTheVelocityLimitCurve)  // NOLINT
{
  // Random waypoints whose velocity limit curve, on a blend, is one the minimum acceleration leaves upwards over a
  // stretch shorter than the switching-point search's step. The search steps over the switching point at its end, and
  // the backward pass from the next one runs into the curve where it can be followed: it follows the curve back to the
  // missed switching point, so the joints keep both their velocity and their acceleration limits
  Eigen::MatrixXd waypoints(3, 5);
  waypoints << -2.2930734992603023e-05, -0.0016107799230831083, -0.00014265432329841788, 1.2322781876528621e-05,
      0.0030838206421955985, 0.0047555439308913953, 0.0016062787816977292, -0.00017288736333279179,
      -0.00015422720475029189, 0.0030464837355822913, -0.00022617891314977157, 0.0032965259014927201,
      -0.0042005718306406762, -0.0023208713057997652, 0.0027229295563645731;
  Eigen::VectorXd max_velocity(5);
  max_velocity << 0.045888419194629368, 0.060937175896213322, 0.32512169210322872, 0.070142677495405467,
      1.7674520026092115;
  Eigen::VectorXd max_acceleration(5);
  max_acceleration << 8.7795326671209892, 0.83528092692412692, 3.0906442186194156, 7.1410966350591236,
      6.1026167236022086;
  const Path path(asWaypoints(waypoints), 0.1);
  const Trajectory trajectory(path, max_velocity, max_acceleration);
  ASSERT_TRUE(trajectory.isValid());
  EXPECT_LT(worstAccelerationInSteps(path, trajectory, max_acceleration, 0.001), 1.05);

  const double probe = 1e-4;
  double worst_velocity{ 0 };
  for (int k = 0; k * probe < trajectory.getDuration(); ++k)
  {
    const Eigen::VectorXd velocity = trajectory.getVelocity(trajectory.getPathData(k * probe));
    worst_velocity = std::max(worst_velocity, velocity.cwiseAbs().cwiseQuotient(max_velocity).maxCoeff());
  }
  EXPECT_LT(worst_velocity, 1.05);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, forwardPassResumesFromTheLimitCurve)  // NOLINT
{
  // Random waypoints whose forward pass, at maximum acceleration, steps over the acceleration limit curve where the
  // curve is a trajectory source: the pass goes on from where it meets the curve, at the maximum acceleration there, so
  // the step after it stays within the joint limits
  std::vector<Program> programs(3);
  programs[0].waypoints.resize(5, 2);
  programs[0].waypoints << 0, 0, -0.10980900312173084, 0.12921521884355416, -0.46425537607599421, -0.058102480488199465,
      -0.13452936152184547, 0.16480394779416821, -0.34854167158984395, 0.52387798484645132;
  programs[0].max_velocity = Eigen::Vector2d(1.4501509567057571, 0.71638431631216781);
  programs[0].max_acceleration = Eigen::Vector2d(1.2779153826778802, 0.64177699985908221);
  programs[1].waypoints.resize(8, 2);
  programs[1].waypoints << 0, 0, 0.31873937887875314, -0.067088614078083891, -0.050478232389870537,
      -0.14236547044146933, -0.095055134797153079, -0.42200483357440399, 0.25023462766391824, -0.27687719669736277,
      0.39047993367279155, -0.5901762116020437, 0.48334872494245695, -0.92194461326151944, 0.69184396076842436,
      -0.57587448849224043;
  programs[1].max_velocity = Eigen::Vector2d(0.79273718477203303, 1.3645328495328053);
  programs[1].max_acceleration = Eigen::Vector2d(0.67597261489283156, 1.3504452764157211);
  programs[2].waypoints.resize(8, 2);
  programs[2].waypoints << 0, 0, 0.32284073023068338, 0.014948651937841629, 0.30831576035604624, -0.20510791245988383,
      0.072823210642827485, -0.58215076273145971, 0.39640388932966014, -0.21949932926429772, 0.054335459058948599,
      -0.43673133303061246, 0.25311519224786749, -0.2522919437838666, 0.13250164349099702, 0.086316444718103735;
  programs[2].max_velocity = Eigen::Vector2d(1.4902996978541942, 0.89353823821651934);
  programs[2].max_acceleration = Eigen::Vector2d(0.51169207862795196, 1.0204567349559333);
  expectValidWithinAccelerationLimits(programs);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, backwardPassMeetsAForwardPassThatBisectsInPlace)  // NOLINT
{
  // Random waypoints whose forward pass meets the limit curve at a trajectory sink within the bisection's accuracy of
  // its last step, so the bisection does not move off that step. The backward pass from the next switching point meets
  // the forward pass's last step just past its end
  Eigen::MatrixXd waypoints(3, 6);
  waypoints << -0.30443917496351525, -0.0028133120498074482, 0.31211100615856335, -0.315922920410666,
      0.053211171215259062, 0.14459871817212222, -0.45750788392577307, 0.098268445917721325, 0.52528186340188909,
      -0.66147141570575685, -0.061127912378383636, 0.0096634472241407254, -0.24623786424527244, 0.20630124427067426,
      0.29736743293493151, -0.62493592819447541, 0.18314525690534592, 0.011883510924527009;
  Eigen::VectorXd max_velocity(6);
  max_velocity << 0.065031784434176634, 0.061563990385287273, 0.033266665611414115, 1.625198996209601,
      1.0655450959686339, 0.13056417450598909;
  Eigen::VectorXd max_acceleration(6);
  max_acceleration << 3.4639364052978197, 9.189422864907602, 1.5392073729796065, 0.20679845926054924,
      0.52951823437152756, 0.16490567466279832;

  const Path path(asWaypoints(waypoints), 0.001);
  const Trajectory trajectory(path, max_velocity, max_acceleration);
  ASSERT_TRUE(trajectory.isValid());
  EXPECT_LT(worstAccelerationInSteps(path, trajectory, max_acceleration, 0.001), 1.05);

  // Lookups find the steps in order: each step found starts later, and further along the path, than the one before
  const double probe = 1e-5;
  PathData previous = trajectory.getPathData(0.0);
  for (int k = 1; k * probe < trajectory.getDuration(); ++k)
  {
    const PathData data = trajectory.getPathData(k * probe);
    if (data.prev_time == previous.prev_time)
      continue;
    EXPECT_GT(data.prev_time, previous.prev_time);
    EXPECT_GT(data.prev_path_pos, previous.prev_path_pos);
    previous = data;
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, firstStepOverTheLimitCurveAtASinkFails)  // NOLINT
{
  // Waypoints whose linear lead-in is too short for the path to keep, so the path starts on a blend. The first step
  // from rest is shorter than the bisection's accuracy and ends over the acceleration limit curve, where the curve is a
  // trajectory sink. The backward pass then has only the start to meet, and the trajectory is invalid. The input is
  // feasible: the failure is a limit of the fixed-step integration, expected here so that it stays a reported
  // failure. An integration that resolves such a step makes these trajectories valid and inverts this expectation
  const Eigen::Vector2d max_velocity(1, 1);
  const Path path03({ Eigen::Vector2d(0, 0), Eigen::Vector2d(2e-6, 0), Eigen::Vector2d(2e-6 - 0.3, 1) }, 0.1);
  EXPECT_FALSE(Trajectory(path03, max_velocity, Eigen::Vector2d(1.5, 1)).isValid());
  const Path path05({ Eigen::Vector2d(0, 0), Eigen::Vector2d(2e-6, 0), Eigen::Vector2d(2e-6 - 0.5, 1) }, 0.1);
  EXPECT_FALSE(Trajectory(path05, max_velocity, Eigen::Vector2d(1.9, 1)).isValid());
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, firstStepOverTheLimitCurveAtASourceFails)  // NOLINT
{
  // Waypoints whose path starts on a blend shorter than the bisection's accuracy. The first step from rest ends over
  // the acceleration limit curve, and the bisection cannot move off the start, which is stored twice. The forward
  // pass's test, reading the curve's slope over a window wider than the blend, takes the curve for a trajectory source
  // and goes on from the overshoot. The zero-length step from rest has no duration, and the trajectory is invalid
  const Path path({ Eigen::Vector2d(0, 0), Eigen::Vector2d(2e-6, 0), Eigen::Vector2d(2e-6 - 0.01, 0.01) }, 0.001);
  EXPECT_FALSE(Trajectory(path, Eigen::Vector2d(0.001, 0.001), Eigen::Vector2d(1, 1)).isValid());
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, forwardPassFromABlendJoinPassesUnderALimitCurveMinimum)  // NOLINT
{
  // Random waypoints whose forward pass leaves a switching point at a blend's join with a line and passes within 1e-6
  // under a minimum of the acceleration limit curve inside the blend. A pass that leaves the join above the curve there
  // runs into the curve at that minimum, and the backward pass from the next switching point into the curve where it
  // is a trajectory source. The passes leave the join from a velocity at which their first steps keep the limits at
  // both ends, and meet within the limits
  Eigen::MatrixXd waypoints(4, 5);
  waypoints << 0, 0, 0, 0, 0, -0.0029639032011002254, 0.0020510370352774566, 0.0040300671971524541,
      -0.0047612677431051187, -0.0027529781771944328, -0.0064835641554197871, 0.0020019997423147903,
      0.0050798773240696331, -0.0049034439926963838, -0.0017106959533189957, -0.0020077305535573823,
      0.0021996012235917426, 0.0072974469408069332, -0.0046547169496960411, -0.0017139030193928557;
  Eigen::VectorXd max_velocity(5);
  max_velocity << 0.32985713279237505, 0.29405525886767059, 0.075388175313541708, 0.26641256490296494,
      0.18976748030495383;
  Eigen::VectorXd max_acceleration(5);
  max_acceleration << 0.26920491935111585, 0.56066610853673182, 0.13433097819345818, 8.5582362964121792,
      1.4551318953581036;
  expectValidWithinAccelerationLimits({ { waypoints, max_velocity, max_acceleration, 0.01 } });
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, backwardPassCrossingTheLimitCurveAtASinkGoesOn)  // NOLINT
{
  // Random waypoints whose backward pass lands just above the acceleration limit curve, by its integration error,
  // where the curve is a trajectory sink: no trajectory from a switching point runs into the curve there, so the
  // pass goes on, and meets the forward pass within the limits
  Eigen::MatrixXd waypoints(9, 4);
  waypoints << 0, 0, 0, 0, 0.00021360180641786131, 0.0020049608824262346, -0.0033956394303823025,
      0.00060421046708290522, 0.0033003072925792344, 0.0030951467284016055, -0.0047881278999039609,
      -0.002837905823508713, 0.0069010683355854308, 0.0030926779942240076, -0.0048115258812023365,
      0.0019724193347868181, 0.0088615784969273657, 0.0044703974534552327, -0.0064690330895658009,
      0.0051778666158200214, 0.0084355623885808296, 0.00072613676141350782, -0.0054865157906773083,
      0.0037423966214623801, 0.0095788523747208226, -0.00019003990483944634, -0.0089398543953846839,
      -0.0012375541790336933, 0.0091698481728077277, -0.00019535502857755656, -0.010713895767783034,
      -0.0047202590059606435, 0.0090909838985725362, -0.00035220412907587179, -0.0086063413498631454,
      -0.0059350609551244073;
  const Eigen::Vector4d max_velocity(0.34059937303557847, 0.2055463716735314, 1.2925572530012255, 0.38050396317706509);
  const Eigen::Vector4d max_acceleration(
      0.44328089824454459, 1.0310807118357996, 1.1691159653097756, 0.35654289255310595);
  expectValidWithinAccelerationLimits({ { waypoints, max_velocity, max_acceleration, 0.001 } });
}

namespace
{
CompositeInstruction programOf(const std::vector<Eigen::VectorXd>& positions)
{
  CompositeInstruction program;
  for (const auto& q : positions)
    program.push_back(
        MoveInstruction(StateWaypoint({ "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6" }, q),
                        MoveInstructionType::FREESPACE));
  return program;
}

Eigen::VectorXd joints(double q1, double q2 = 0, double q3 = 0)
{
  return (Eigen::VectorXd(6) << q1, q2, q3, 0, 0, 0).finished();
}

const StateWaypointPoly& waypointAt(const CompositeInstruction& program, std::size_t i)
{
  return program.flatten(moveFilter)[i].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
}

}  // namespace

CompositeInstruction TimeOptimalTrajectoryGenerationUnit::runWithinLimits(
    const std::vector<Eigen::VectorXd>& positions,
    const TimeOptimalTrajectoryGenerationCompositeProfile::Ptr& profile) const
{
  CompositeInstruction program = programOf(positions);
  EXPECT_TRUE(computeWithOverrideProfile(program, profile));
  test_suite::expectTimesStrictlyIncreasing(program);
  test_suite::expectVelocitiesWithinLimits(program, Eigen::VectorXd::Ones(6));
  test_suite::expectAccelerationsWithinLimits(program, Eigen::VectorXd::Ones(6));
  return program;
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, reversalsAreTimedWithAStop)  // NOLINT
{
  const auto profile = createOverrideProfile();
  const auto run = [&](const std::vector<Eigen::VectorXd>& positions) { return runWithinLimits(positions, profile); };
  const auto leg = [&](const Eigen::VectorXd& from, const Eigen::VectorXd& to) {
    return Trajectory(Path({ from, to }, profile->path_tolerance), Eigen::VectorXd::Ones(6), Eigen::VectorXd::Ones(6))
        .getDuration();
  };

  // Out and back, on one joint and on three: the turn is passed at rest, after the motion out
  for (const Eigen::VectorXd& out : { joints(1), joints(1, -0.5, 0.25) })
  {
    const CompositeInstruction program = run({ joints(0), out, joints(0) });
    const auto& turn = waypointAt(program, 1);
    EXPECT_TRUE(turn.getVelocity().isZero(0.0));
    expectSameBits(turn.getTime(), leg(joints(0), out));
  }

  // Several turns in a row, each after the legs before it
  const CompositeInstruction back_and_forth = run({ joints(0), joints(1), joints(0), joints(1) });
  EXPECT_TRUE(waypointAt(back_and_forth, 1).getVelocity().isZero(0.0));
  EXPECT_TRUE(waypointAt(back_and_forth, 2).getVelocity().isZero(0.0));
  expectSameBits(waypointAt(back_and_forth, 2).getTime(), leg(joints(0), joints(1)) + leg(joints(1), joints(0)));

  // Turns among collinear waypoints, which go straight on
  const CompositeInstruction mixed = run({ joints(0), joints(0.5), joints(1), joints(0.5), joints(0), joints(0.5) });
  EXPECT_GT(waypointAt(mixed, 1).getVelocity().norm(), 0.0);
  EXPECT_TRUE(waypointAt(mixed, 2).getVelocity().isZero(0.0));
  EXPECT_GT(waypointAt(mixed, 3).getVelocity().norm(), 0.0);
  EXPECT_TRUE(waypointAt(mixed, 4).getVelocity().isZero(0.0));

  // A turn next to the final run, which moves the last point onto the goal
  const CompositeInstruction near_goal = run({ joints(0), joints(1), joints(0), joints(0.0005) });
  ASSERT_EQ(near_goal.size(), 3);
  EXPECT_TRUE(waypointAt(near_goal, 1).getVelocity().isZero(0.0));

  // A goal a hair away from the start, within min_angle_change, still timed
  const CompositeInstruction hair = run({ joints(0), joints(1e-12) });
  ASSERT_EQ(hair.size(), 2);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, sharpCornersBlendOrStop)  // NOLINT
{
  auto profile = createOverrideProfile();
  const auto run = [&](const std::vector<Eigen::VectorXd>& positions) { return runWithinLimits(positions, profile); };

  // A sharp corner on long segments still blends, so the motion goes on through it
  const CompositeInstruction blended = run({ joints(0), joints(1), joints(0, 0.15) });
  EXPECT_GT(waypointAt(blended, 1).getVelocity().norm(), 0.0);

  // The same corner on segments too short for a blend the integration resolves stops instead
  const CompositeInstruction stopped = run({ joints(0), joints(0.002), joints(0, 0.0003) });
  EXPECT_TRUE(waypointAt(stopped, 1).getVelocity().isZero(0.0));

  // Just short of a reversal: a turn of pi - 0.006, blended on long segments, stopped on short ones
  const double turn = M_PI - 0.006;
  const Eigen::VectorXd back = joints(std::cos(turn), std::sin(turn));
  EXPECT_GT(waypointAt(run({ joints(0), joints(1), joints(1) + back }), 1).getVelocity().norm(), 0.0);
  EXPECT_TRUE(waypointAt(run({ joints(0), joints(0.01), joints(0.01) + (0.01 * back) }), 1).getVelocity().isZero(0.0));

  // Straight on, and nearly straight on, at deflections from 1e-6 to 1e-3 rad
  for (double deflection : { 0.0, 1e-6, 1e-5, 1e-4, 1e-3 })
    run({ joints(0), joints(0.5), joints(1.0, 0.5 * deflection) });

  // A dense path, with segments shorter than the integration's switching-point scan
  profile->min_angle_change = 1e-5;
  std::vector<Eigen::VectorXd> dense;
  for (int i = 0; i <= 600; ++i)
    dense.push_back(joints(0.3 * std::sin(i * 0.0015), 0.3 * (1.0 - std::cos(i * 0.0015)), 0.0002 * i));
  run(dense);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, blendedCornersMoveOntoTheBlend)  // NOLINT
{
  auto profile = createOverrideProfile();
  const auto run = [&](const std::vector<Eigen::VectorXd>& positions, double path_tolerance) {
    profile->path_tolerance = path_tolerance;
    return runWithinLimits(positions, profile);
  };
  const auto expectAt = [](const CompositeInstruction& program, std::size_t i, const Eigen::VectorXd& expected) {
    EXPECT_TRUE(waypointAt(program, i).getPosition().isApprox(expected, 1e-12))
        << "waypoint " << i << ": " << waypointAt(program, i).getPosition().transpose();
  };
  const auto expectUnchanged = [](const CompositeInstruction& program, std::size_t i, const Eigen::VectorXd& input) {
    expectSameBits(waypointAt(program, i).getPosition(), input);
  };

  // A right angle at tolerance 0.1: the corner moves onto the middle of its blend, 0.1 from it
  const double cut = 0.1 / std::sqrt(2.0);
  const CompositeInstruction corner = run({ joints(0), joints(1), joints(1, 1) }, 0.1);
  expectUnchanged(corner, 0, joints(0));
  expectAt(corner, 1, joints(1 - cut, cut));
  expectUnchanged(corner, 2, joints(1, 1));

  // Two corners whose blends meet, with no line between them
  const double half = 0.5 / std::sqrt(2.0);
  const CompositeInstruction meeting = run({ joints(0), joints(1), joints(1, 1), joints(2, 1) }, 0.5);
  expectAt(meeting, 1, joints(0.5 + half, 0.5 - half));
  expectAt(meeting, 2, joints(1.5 - half, 0.5 + half));

  // Waypoints the path runs straight through stay as they were, in any direction
  const std::vector<Eigen::VectorXd> line{
    joints(0), joints(0.3, 0.2, -0.1), joints(0.6, 0.4, -0.2), joints(0.9, 0.6, -0.3)
  };
  const CompositeInstruction straight = run(line, 0.1);
  for (std::size_t i = 0; i < line.size(); ++i)
    expectUnchanged(straight, i, line[i]);

  // A stop at a corner too sharp to blend keeps its waypoint
  expectUnchanged(run({ joints(0), joints(0.002), joints(0, 0.0003) }, 0.1), 1, joints(0.002));

  // A stop where the path turns back keeps its waypoint; the corner before it, in the same piece, moves
  const CompositeInstruction turn = run({ joints(0), joints(1), joints(1, 1), joints(1) }, 0.1);
  expectAt(turn, 1, joints(1 - cut, cut));
  expectUnchanged(turn, 2, joints(1, 1));
  expectUnchanged(turn, 3, joints(1));

  // With a repeat removed before it, the corner's own waypoint moves
  const CompositeInstruction repeat = run({ joints(0), joints(0), joints(1), joints(1, 1) }, 0.1);
  ASSERT_EQ(repeat.size(), 3);
  expectAt(repeat, 1, joints(1 - cut, cut));

  // The moved waypoint's velocity runs along the path there, at 45 degrees through the right angle
  const Eigen::VectorXd v = waypointAt(corner, 1).getVelocity();
  EXPECT_NEAR(v[0], v[1], 1e-9 * v.norm()) << v.transpose();
  EXPECT_GT(v[0], 0.0);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathTellsWhichWaypointsAreBlended)  // NOLINT
{
  const std::list<Eigen::VectorXd> waypoints{
    Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(2, 0), Eigen::Vector2d(2, 1)
  };
  const Path blended(waypoints, 0.1);
  ASSERT_EQ(blended.getMapping().size(), waypoints.size());
  EXPECT_FALSE(blended.isBlended(0));
  EXPECT_FALSE(blended.isBlended(1));  // straight on
  EXPECT_TRUE(blended.isBlended(2));
  EXPECT_FALSE(blended.isBlended(3));

  const Path unblended(waypoints, 0.0);
  for (std::size_t i = 0; i < waypoints.size(); ++i)
    EXPECT_FALSE(unblended.isBlended(i)) << i;
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, coreStartsAtAStartVelocity)  // NOLINT
{
  // A unit line, with an acceleration limit of 1 and room to brake from up to sqrt(2) by its end
  const Path line({ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0) }, 0.1);
  const Eigen::Vector2d fast(10, 10);
  const Eigen::Vector2d unit(1, 1);

  const Trajectory moving(line, fast, unit, 0.001, 1.0);
  ASSERT_TRUE(moving.isValid());
  expectSameBits(moving.getPathData(0.0).path_vel, 1.0);
  EXPECT_LT(moving.getDuration(), Trajectory(line, fast, unit).getDuration());
  EXPECT_LT(worstAccelerationInSteps(line, moving, unit, 0.001), 1.05);

  // Braking room
  EXPECT_TRUE(Trajectory(line, fast, unit, 0.001, std::sqrt(2.0) * 0.999).isValid());
  EXPECT_FALSE(Trajectory(line, fast, unit, 0.001, std::sqrt(2.0) * 1.001).isValid());

  // The velocity limit, which a start exactly at it meets, also where the limit is not exactly representable
  EXPECT_TRUE(Trajectory(line, unit, unit, 0.001, 1.0).isValid());
  const Path diagonal({ Eigen::Vector2d(0, 0), Eigen::Vector2d(0.3, 0.7) }, 0.1);
  EXPECT_TRUE(Trajectory(diagonal, unit, unit, 0.001, Eigen::Vector2d(0.3, 0.7).norm() / 0.7).isValid());
  EXPECT_FALSE(Trajectory(line, unit, unit, 0.001, 1.5).isValid());
  for (double bad : { -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity() })
    EXPECT_FALSE(Trajectory(line, fast, unit, 0.001, bad).isValid()) << bad;

  // A straight lead-in to a tight corner, which slows the path to a crawl: braking from 1.2 takes 0.72 of the 0.5 there
  // is, from 0.6 only 0.18
  const Path lead_in({ Eigen::Vector2d(0, 0), Eigen::Vector2d(0.5, 0), Eigen::Vector2d(0.5, 1) }, 0.001);
  EXPECT_FALSE(Trajectory(lead_in, fast, unit, 0.001, 1.2).isValid());
  EXPECT_TRUE(Trajectory(lead_in, fast, unit, 0.001, 0.6).isValid());
}

namespace
{
/**
 * @brief Expect compute to reject a boundary velocity that points backwards or sideways, is too fast, or is malformed,
 * and one on a program that does not move; program(positions, velocity) sets the boundary waypoint's velocity
 */
template <typename Program, typename Compute>
void expectBadBoundaryVelocitiesRejected(const Program& program, const Compute& compute)
{
  const std::vector<Eigen::VectorXd> line{ joints(0), joints(1), joints(2) };
  const double off = 1e-2;
  for (const Eigen::VectorXd& bad : { joints(-0.5),
                                      Eigen::VectorXd(joints(0.5 * std::cos(off), 0.5 * std::sin(off))),
                                      joints(1.5),
                                      Eigen::VectorXd(Eigen::VectorXd::Constant(5, 0.1)),
                                      Eigen::VectorXd(Eigen::VectorXd::Zero(5)),
                                      joints(std::numeric_limits<double>::quiet_NaN()) })
  {
    CompositeInstruction rejected = program(line, bad);
    EXPECT_FALSE(compute(rejected)) << bad.transpose();
  }
  CompositeInstruction still = program({ joints(0), joints(0) }, joints(0.5));
  EXPECT_FALSE(compute(still));
}
}  // namespace

TEST_F(TimeOptimalTrajectoryGenerationUnit, computeStartsAtTheFirstWaypointsVelocity)  // NOLINT
{
  auto profile = createOverrideProfile();
  const auto compute = [&](CompositeInstruction& p) { return computeWithOverrideProfile(p, profile); };
  const auto program = [](const std::vector<Eigen::VectorXd>& positions, const Eigen::VectorXd& start_velocity) {
    CompositeInstruction p = programOf(positions);
    p.front().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().setVelocity(start_velocity);
    return p;
  };
  const std::vector<Eigen::VectorXd> line{ joints(0), joints(1), joints(2) };
  const Eigen::VectorXd along = joints(0.5);

  // Ignored unless the profile asks for it
  CompositeInstruction ignored = program(line, along);
  CompositeInstruction at_rest = programOf(line);
  ASSERT_TRUE(compute(ignored));
  ASSERT_TRUE(compute(at_rest));
  for (std::size_t i = 0; i < line.size(); ++i)
    expectSameBits(waypointAt(ignored, i).getTime(), waypointAt(at_rest, i).getTime());

  profile->use_start_velocity = true;
  CompositeInstruction moving = program(line, along);
  ASSERT_TRUE(compute(moving));
  EXPECT_TRUE(waypointAt(moving, 0).getVelocity().isApprox(along, 1e-12)) << waypointAt(moving, 0).getVelocity();
  test_suite::expectTimesStrictlyIncreasing(moving);
  test_suite::expectVelocitiesWithinLimits(moving, Eigen::VectorXd::Ones(6));
  test_suite::expectAccelerationsWithinLimits(moving, Eigen::VectorXd::Ones(6));
  EXPECT_LT(waypointAt(moving, 2).getTime(), waypointAt(at_rest, 2).getTime());

  // Across a stop where the path turns back, only the motion out starts moving
  CompositeInstruction turn = program({ joints(0), joints(1), joints(0) }, along);
  ASSERT_TRUE(compute(turn));
  EXPECT_TRUE(waypointAt(turn, 1).getVelocity().isZero(0.0));

  // A goal within min_angle_change of the start, or of the last point kept, sets the direction itself
  CompositeInstruction hair = program({ joints(0), joints(0.0005) }, joints(0.01));
  EXPECT_TRUE(compute(hair));
  CompositeInstruction near_goal = program({ joints(0), joints(1), joints(1.0005) }, along);
  ASSERT_TRUE(compute(near_goal));
  EXPECT_TRUE(waypointAt(near_goal, 0).getVelocity().isApprox(along, 1e-12));

  // A slightly tilted start velocity is taken along the path
  const double tilt = 5e-4;
  CompositeInstruction tilted = program(line, joints(0.5 * std::cos(tilt), 0.5 * std::sin(tilt)));
  ASSERT_TRUE(compute(tilted));
  EXPECT_NEAR(waypointAt(tilted, 0).getVelocity()[1], 0.0, 1e-12);
  EXPECT_NEAR(waypointAt(tilted, 0).getVelocity()[0], 0.5 * std::cos(tilt), 1e-12);

  // At the limit in two joints, turned onto a path slightly off their diagonal, the start is capped at the limit there
  const double off_diagonal = (M_PI / 4) - 5e-4;
  const Eigen::VectorXd step = joints(std::cos(off_diagonal), std::sin(off_diagonal));
  CompositeInstruction capped = program({ joints(0), step, 2 * step }, joints(1, 1));
  ASSERT_TRUE(compute(capped));
  const Eigen::VectorXd capped_velocity = waypointAt(capped, 0).getVelocity();
  EXPECT_NEAR(capped_velocity[0], 1.0, 1e-12) << capped_velocity.transpose();
  EXPECT_NEAR(capped_velocity[1], std::tan(off_diagonal), 1e-12) << capped_velocity.transpose();

  expectBadBoundaryVelocitiesRejected(program, compute);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, coreEndsAtAnEndVelocity)  // NOLINT
{
  // A unit line, with an acceleration limit of 1 and room to reach up to sqrt(2) by its end
  const Path line({ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0) }, 0.1);
  const Eigen::Vector2d fast(10, 10);
  const Eigen::Vector2d unit(1, 1);

  const Trajectory moving(line, fast, unit, 0.001, 0.0, 1.0);
  ASSERT_TRUE(moving.isValid());
  EXPECT_NEAR(moving.getPathData(moving.getDuration()).path_vel, 1.0, 1e-9);
  EXPECT_LT(moving.getDuration(), Trajectory(line, fast, unit).getDuration());
  EXPECT_LT(worstAccelerationInSteps(line, moving, unit, 0.001), 1.05);

  // Room to reach it; exactly sqrt(2) is not, as the integration's chords lie below the curve
  EXPECT_TRUE(Trajectory(line, fast, unit, 0.001, 0.0, std::sqrt(2.0) * 0.999).isValid());
  EXPECT_FALSE(Trajectory(line, fast, unit, 0.001, 0.0, std::sqrt(2.0) * 1.001).isValid());

  // The velocity limit, which an end exactly at it meets, also where the limit is not exactly representable
  EXPECT_TRUE(Trajectory(line, unit, unit, 0.001, 0.0, 1.0).isValid());
  const Path diagonal({ Eigen::Vector2d(0, 0), Eigen::Vector2d(0.3, 0.7) }, 0.1);
  EXPECT_TRUE(Trajectory(diagonal, unit, unit, 0.001, 0.0, Eigen::Vector2d(0.3, 0.7).norm() / 0.7).isValid());
  EXPECT_FALSE(Trajectory(line, unit, unit, 0.001, 0.0, 1.5).isValid());
  for (double bad : { -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity() })
    EXPECT_FALSE(Trajectory(line, fast, unit, 0.001, 0.0, bad).isValid()) << bad;

  // Ending at the cruise velocity saves the braking, half a second here; starting at it too saves the acceleration
  const Path long_line({ Eigen::Vector2d(0, 0), Eigen::Vector2d(5, 0) }, 0.1);
  const Trajectory cruising(long_line, unit, unit, 0.001, 0.0, 1.0);
  ASSERT_TRUE(cruising.isValid());
  EXPECT_NEAR(cruising.getDuration(), 5.5, 1e-6);
  EXPECT_NEAR(Trajectory(long_line, unit, unit, 0.001, 1.0, 1.0).getDuration(), 5.0, 1e-6);

  // The cruise holds to the end, at the limit and without the braking the last steps would otherwise read
  const double end = cruising.getDuration();
  for (int i = 0; i <= 100; ++i)
  {
    const PathData data = cruising.getPathData(end - (i * 1e-4));
    EXPECT_NEAR(data.path_vel, 1.0, 1e-9) << i;
  }
  EXPECT_NEAR(cruising.getAcceleration(cruising.getPathData(end)).cwiseAbs().maxCoeff(), 0.0, 1e-9);

  // Past a blend the backward pass from an end velocity out of reach must not leave the limit curve; within reach it
  // keeps the limit
  const Path corner({ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 1), Eigen::Vector2d(1, 1.3) }, 0.1);
  EXPECT_FALSE(Trajectory(corner, unit, unit, 0.001, 0.0, 1.0).isValid());
  const Trajectory reachable(corner, unit, unit, 0.001, 0.0, 0.6);
  ASSERT_TRUE(reachable.isValid());
  EXPECT_NEAR(reachable.getPathData(reachable.getDuration()).path_vel, 0.6, 1e-9);
  EXPECT_LT(worstAccelerationInSteps(corner, reachable, unit, 0.001), 1.05);
  for (int i = 0; i * 1e-4 <= reachable.getDuration(); ++i)
    EXPECT_LE(reachable.getVelocity(reachable.getPathData(i * 1e-4)).cwiseAbs().maxCoeff(), 1.0 + 1e-6) << i;
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, computeEndsAtTheLastWaypointsVelocity)  // NOLINT
{
  auto profile = createOverrideProfile();
  const auto compute = [&](CompositeInstruction& p) { return computeWithOverrideProfile(p, profile); };
  const auto program = [](const std::vector<Eigen::VectorXd>& positions, const Eigen::VectorXd& end_velocity) {
    CompositeInstruction p = programOf(positions);
    p.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().setVelocity(end_velocity);
    return p;
  };
  const std::vector<Eigen::VectorXd> line{ joints(0), joints(1), joints(2) };
  const Eigen::VectorXd along = joints(0.5);

  // Ignored unless the profile asks for it
  CompositeInstruction ignored = program(line, along);
  CompositeInstruction at_rest = programOf(line);
  ASSERT_TRUE(compute(ignored));
  ASSERT_TRUE(compute(at_rest));
  for (std::size_t i = 0; i < line.size(); ++i)
    expectSameBits(waypointAt(ignored, i).getTime(), waypointAt(at_rest, i).getTime());
  EXPECT_TRUE(waypointAt(ignored, 2).getVelocity().isZero(0.0));

  profile->use_end_velocity = true;
  CompositeInstruction moving = program(line, along);
  ASSERT_TRUE(compute(moving));
  expectSameBits(waypointAt(moving, 2).getVelocity(), along);
  test_suite::expectTimesStrictlyIncreasing(moving);
  test_suite::expectVelocitiesWithinLimits(moving, Eigen::VectorXd::Ones(6));
  test_suite::expectAccelerationsWithinLimits(moving, Eigen::VectorXd::Ones(6));
  EXPECT_LT(waypointAt(moving, 2).getTime(), waypointAt(at_rest, 2).getTime());

  // A zero end velocity ends at rest, as without the flag
  CompositeInstruction zero = program(line, joints(0));
  ASSERT_TRUE(compute(zero));
  for (std::size_t i = 0; i < line.size(); ++i)
    expectSameBits(waypointAt(zero, i).getTime(), waypointAt(at_rest, i).getTime());

  // A slightly tilted end velocity is taken along the path
  const double tilt = 5e-4;
  CompositeInstruction tilted = program(line, joints(0.5 * std::cos(tilt), 0.5 * std::sin(tilt)));
  ASSERT_TRUE(compute(tilted));
  EXPECT_NEAR(waypointAt(tilted, 2).getVelocity()[1], 0.0, 1e-12);
  EXPECT_NEAR(waypointAt(tilted, 2).getVelocity()[0], 0.5 * std::cos(tilt), 1e-12);

  // At the limit in two joints, turned onto a path slightly off their diagonal, the end is capped at the limit there
  const double off_diagonal = (M_PI / 4) - 5e-4;
  const Eigen::VectorXd step = joints(std::cos(off_diagonal), std::sin(off_diagonal));
  CompositeInstruction capped = program({ joints(0), step, 2 * step }, joints(1, 1));
  ASSERT_TRUE(compute(capped));
  const Eigen::VectorXd capped_velocity = waypointAt(capped, 2).getVelocity();
  EXPECT_NEAR(capped_velocity[0], 1.0, 1e-12) << capped_velocity.transpose();
  EXPECT_NEAR(capped_velocity[1], std::tan(off_diagonal), 1e-12) << capped_velocity.transpose();

  // Across a stop where the path turns back, only the motion back ends moving
  CompositeInstruction turn = program({ joints(0), joints(1), joints(0) }, joints(-0.5));
  ASSERT_TRUE(compute(turn));
  EXPECT_TRUE(waypointAt(turn, 1).getVelocity().isZero(0.0));
  EXPECT_TRUE(waypointAt(turn, 2).getVelocity().isApprox(joints(-0.5), 1e-12));

  // Starting and ending moving at once
  profile->use_start_velocity = true;
  CompositeInstruction both = program(line, along);
  both.front().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().setVelocity(along);
  ASSERT_TRUE(compute(both));
  EXPECT_TRUE(waypointAt(both, 0).getVelocity().isApprox(along, 1e-12));
  EXPECT_TRUE(waypointAt(both, 2).getVelocity().isApprox(along, 1e-12));
  profile->use_start_velocity = false;

  // When I/O keeps the goal's run from moving its last point onto the goal, the goal's velocity still ends the motion
  CompositeInstruction blocked = programOf({ joints(0), joints(1) });
  blocked.push_back(SetDigitalInstruction("io", 0, true));
  blocked.push_back(joint1Move(1.0005));
  blocked.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().setVelocity(along);
  ASSERT_TRUE(compute(blocked));
  ASSERT_EQ(blocked.flatten(moveFilter).size(), 2);
  EXPECT_TRUE(waypointAt(blocked, 1).getVelocity().isApprox(along, 1e-12)) << waypointAt(blocked, 1).getVelocity();

  // Out of reach: at the limit right after a corner, or after a short last piece past a stop
  CompositeInstruction corner = program({ joints(0, 0), joints(1, 1), joints(1, 1.3) }, joints(0, 1));
  EXPECT_FALSE(compute(corner));
  CompositeInstruction short_return = program({ joints(0), joints(1), joints(0.9) }, joints(-1));
  EXPECT_FALSE(compute(short_return));

  expectBadBoundaryVelocitiesRejected(program, compute);
}

namespace
{
/** @brief The fewest parts at most max_part long that split interval, found by search rather than division */
std::size_t partsWithin(double interval, double max_part)
{
  auto parts = static_cast<std::size_t>(std::max(1.0, std::ceil(interval / max_part)));
  while (parts > 1 && interval / static_cast<double>(parts - 1) <= max_part)
    --parts;
  while (interval / static_cast<double>(parts) > max_part)
    ++parts;
  return parts;
}

/** @brief The longest part of the intervals split into the given numbers of parts */
double longestPart(const std::vector<double>& intervals, const std::vector<std::size_t>& parts)
{
  double longest{ 0 };
  for (std::size_t i = 0; i < intervals.size(); ++i)
    longest = std::max(longest, intervals[i] / static_cast<double>(parts[i]));
  return longest;
}

/** @brief The shortest longest part of any split of the intervals into num_parts parts, at least one per interval */
double shortestLongestPart(const std::vector<double>& intervals, std::size_t num_parts)
{
  double shortest = std::numeric_limits<double>::infinity();
  for (double interval : intervals)
  {
    for (std::size_t m = 1; m <= num_parts; ++m)
    {
      const double candidate = interval / static_cast<double>(m);
      std::size_t needed{ 0 };
      for (double other : intervals)
        needed += partsWithin(other, candidate);
      if (needed <= num_parts)
        shortest = std::min(shortest, candidate);
    }
  }
  return shortest;
}

std::vector<double> moveTimes(const CompositeInstruction& program)
{
  std::vector<double> times;
  for (const auto& move : program.flatten(moveFilter))
    times.push_back(move.get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime());
  return times;
}

std::vector<boost::uuids::uuid> moveUUIDs(const CompositeInstruction& program)
{
  std::vector<boost::uuids::uuid> uuids;
  for (const auto& move : program.flatten(moveFilter))
    uuids.push_back(move.get().as<MoveInstructionPoly>().getUUID());
  return uuids;
}

/** @brief How far a controller's interpolation through the waypoints strays from the trajectory they were taken from */
struct InterpolationError
{
  /** @brief The largest joint speed of the interpolation */
  double speed{ 0 };
  /** @brief The largest joint position error of the interpolation against the trajectory */
  double position{ 0 };
};

/**
 * @brief Interpolate between consecutive waypoints by a cubic through their positions and velocities, or a quintic
 * through their accelerations too, and compare with the trajectory at the same times
 */
InterpolationError interpolationError(const CompositeInstruction& program, const Trajectory& trajectory, bool quintic)
{
  InterpolationError error;
  const auto moves = program.flatten(moveFilter);
  const Eigen::Index order = quintic ? 6 : 4;
  for (std::size_t i = 1; i < moves.size(); ++i)
  {
    const auto& a = moves[i - 1].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    const auto& b = moves[i].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    const double h = b.getTime() - a.getTime();

    // Row d: the d-th derivative at the start, row per_end + d: at the end; position, velocity and, for the quintic,
    // acceleration. The d-th derivative of t^k is k!/(k-d)! t^(k-d)
    const auto derivative = [](const StateWaypointPoly& w, Eigen::Index d) -> const Eigen::VectorXd& {
      if (d == 0)
        return w.getPosition();
      return d == 1 ? w.getVelocity() : w.getAcceleration();
    };
    Eigen::MatrixXd basis = Eigen::MatrixXd::Zero(order, order);
    Eigen::MatrixXd values(order, a.getPosition().size());
    const Eigen::Index per_end = order / 2;
    for (Eigen::Index d = 0; d < per_end; ++d)
    {
      for (Eigen::Index k = d; k < order; ++k)
      {
        double falling{ 1 };
        for (Eigen::Index i = 0; i < d; ++i)
          falling *= static_cast<double>(k - i);
        basis(d, k) = (k == d) ? falling : 0.0;
        basis(per_end + d, k) = falling * std::pow(h, static_cast<double>(k - d));
      }
      values.row(d) = derivative(a, d).transpose();
      values.row(per_end + d) = derivative(b, d).transpose();
    }
    const Eigen::MatrixXd coefficients = basis.fullPivLu().solve(values);

    const int samples = 50;
    for (int j = 1; j < samples; ++j)
    {
      const double t = h * j / samples;
      Eigen::VectorXd powers(order);
      Eigen::VectorXd derivative_powers = Eigen::VectorXd::Zero(order);
      for (Eigen::Index k = 0; k < order; ++k)
      {
        powers[k] = std::pow(t, static_cast<double>(k));
        if (k > 0)
          derivative_powers[k] = static_cast<double>(k) * std::pow(t, static_cast<double>(k - 1));
      }
      const Eigen::VectorXd position = coefficients.transpose() * powers;
      const Eigen::VectorXd velocity = coefficients.transpose() * derivative_powers;
      const Eigen::VectorXd reference = trajectory.getPosition(trajectory.getPathData(a.getTime() + t));
      error.speed = std::max(error.speed, velocity.cwiseAbs().maxCoeff());
      error.position = std::max(error.position, (position - reference).cwiseAbs().maxCoeff());
    }
  }
  return error;
}
}  // namespace

TEST_F(TimeOptimalTrajectoryGenerationUnit, splitIntervalsWithinAPart)  // NOLINT
{
  using tesseract::time_parameterization::totg::splitIntervalsWithin;
  EXPECT_EQ(splitIntervalsWithin({ 0.05, 0.08, 0.1, 0.12, 0.15, 0.2, 0.0, 0.04 }, 0.05),
            (std::vector<std::size_t>{ 1, 2, 2, 3, 3, 4, 1, 1 }));

  // Each part is within max_part to rounding, and one part fewer would not be
  std::mt19937 generator(5);
  std::uniform_real_distribution<double> length(0.0, 3.0);
  for (int trial = 0; trial < 1000; ++trial)
  {
    const std::vector<double> intervals{ length(generator), length(generator) };
    const double max_part = 0.001 + (length(generator) / 10);
    const auto parts = splitIntervalsWithin(intervals, max_part);
    for (std::size_t i = 0; i < intervals.size(); ++i)
    {
      ASSERT_GE(parts[i], 1);
      EXPECT_LE(intervals[i] / static_cast<double>(parts[i]), max_part * (1 + 1e-15));
      if (parts[i] > 1)
      {
        EXPECT_GT(intervals[i] / static_cast<double>(parts[i] - 1), max_part * (1 - 1e-15));
      }
    }
  }

  // Extreme parts neither divide by zero nor overflow
  EXPECT_EQ(splitIntervalsWithin({ 1e-16 }, 1e308), (std::vector<std::size_t>{ 1 }));
  EXPECT_EQ(splitIntervalsWithin({ 4.0 }, 1e-300), (std::vector<std::size_t>{ std::size_t{ 1 } << 52 }));
  EXPECT_EQ(splitIntervalsWithin({ 4.0 }, std::numeric_limits<double>::denorm_min()),
            (std::vector<std::size_t>{ std::size_t{ 1 } << 52 }));
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, splitIntervalsIntoAPartCount)  // NOLINT
{
  using tesseract::time_parameterization::totg::splitIntervalsInto;

  // Twelve waypoints 70 ms apart, upsampled to 31: ties go to the earlier interval
  const std::vector<std::size_t> even = splitIntervalsInto(std::vector<double>(11, 0.07), 30);
  EXPECT_EQ(even, (std::vector<std::size_t>{ 3, 3, 3, 3, 3, 3, 3, 3, 2, 2, 2 }));

  // No more parts than intervals leaves one each
  EXPECT_EQ(splitIntervalsInto({ 1.0, 2.0, 3.0 }, 2), (std::vector<std::size_t>{ 1, 1, 1 }));
  EXPECT_EQ(splitIntervalsInto({ 1.0, 2.0, 3.0 }, 3), (std::vector<std::size_t>{ 1, 1, 1 }));
  EXPECT_EQ(splitIntervalsInto({ 1.0, 1.0 }, 3), (std::vector<std::size_t>{ 2, 1 }));
  EXPECT_TRUE(splitIntervalsInto({}, 5).empty());

  // The longest part is as short as any split into that many parts makes it
  std::mt19937 generator(7);
  std::uniform_real_distribution<double> length(0.0, 1.0);
  std::uniform_int_distribution<std::size_t> count(1, 8);
  for (int trial = 0; trial < 300; ++trial)
  {
    std::vector<double> intervals(count(generator));
    for (double& interval : intervals)
      interval = length(generator);
    const std::size_t num_parts = intervals.size() + (count(generator) * 3) - 3;
    const auto parts = splitIntervalsInto(intervals, num_parts);
    ASSERT_EQ(parts.size(), intervals.size());
    EXPECT_EQ(std::accumulate(parts.begin(), parts.end(), std::size_t{ 0 }), num_parts);
    for (std::size_t part : parts)
      EXPECT_GE(part, 1);
    EXPECT_EQ(longestPart(intervals, parts), shortestLongestPart(intervals, num_parts));
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, computeUpsamplesToAnInterval)  // NOLINT
{
  const std::vector<Eigen::VectorXd> line{ joints(0), joints(1) };
  auto profile = createOverrideProfile();
  const CompositeInstruction sparse = runWithinLimits(line, profile);
  profile->upsample_dt = 0.01;
  const CompositeInstruction upsampled = runWithinLimits(line, profile);

  // The originals are written as without upsampling
  const auto sparse_times = moveTimes(sparse);
  const auto times = moveTimes(upsampled);
  ASSERT_EQ(sparse_times.size(), 2);
  ASSERT_EQ(times.size(), partsWithin(sparse_times[1], 0.01) + 1);
  for (std::size_t i : { std::size_t{ 0 }, std::size_t{ 1 } })
  {
    const auto& original = waypointAt(sparse, i);
    const auto& kept = waypointAt(upsampled, i == 0 ? 0 : times.size() - 1);
    expectSameBits(kept.getTime(), original.getTime());
    expectSameBits(kept.getPosition(), original.getPosition());
    expectSameBits(kept.getVelocity(), original.getVelocity());
    expectSameBits(kept.getAcceleration(), original.getAcceleration());
  }

  // Equal parts within the interval, each on the trajectory
  const Path path(std::list<Eigen::VectorXd>(line.begin(), line.end()), profile->path_tolerance);
  const Trajectory trajectory(path, Eigen::VectorXd::Ones(6), Eigen::VectorXd::Ones(6));
  for (std::size_t i = 1; i < times.size(); ++i)
  {
    EXPECT_LE(times[i] - times[i - 1], 0.01 * (1 + 1e-12));
    EXPECT_GT(times[i] - times[i - 1], 0.005);
  }
  for (std::size_t i = 1; i + 1 < times.size(); ++i)
  {
    const auto& sample = waypointAt(upsampled, i);
    const PathData data = trajectory.getPathData(sample.getTime());
    expectSameBits(sample.getPosition(), trajectory.getPosition(data));
    expectSameBits(sample.getVelocity(), trajectory.getVelocity(data));
    expectSameBits(sample.getAcceleration(), trajectory.getAcceleration(data));
  }

  // Every interval between the waypoints kept is split on its own; one already within upsample_dt is left as it is
  const std::vector<Eigen::VectorXd> waypoints{ joints(0), joints(0.3, 0.1), joints(0.302, 0.1), joints(1, 0.5) };
  auto coarse = createOverrideProfile();
  const CompositeInstruction unsplit = runWithinLimits(waypoints, coarse);
  coarse->upsample_dt = 0.05;
  const CompositeInstruction split = runWithinLimits(waypoints, coarse);
  const auto unsplit_times = moveTimes(unsplit);
  EXPECT_EQ(partsWithin(unsplit_times[2] - unsplit_times[1], 0.05), 1);
  const auto split_times = moveTimes(split);
  std::size_t at{ 0 };
  for (std::size_t i = 1; i < unsplit_times.size(); ++i)
  {
    // The waypoints kept keep their times exactly
    const auto next = std::find(split_times.begin(), split_times.end(), unsplit_times[i]);
    ASSERT_NE(next, split_times.end()) << i;
    const auto index = static_cast<std::size_t>(next - split_times.begin());
    EXPECT_EQ(index - at, partsWithin(unsplit_times[i] - unsplit_times[i - 1], 0.05)) << i;
    at = index;
  }
  EXPECT_EQ(at + 1, split_times.size());
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, upsamplingLetsInterpolationFollowTheTrajectory)  // NOLINT
{
  // A long move cruises most of the way, so a polynomial through its two waypoints at rest runs well above the
  // velocity limit
  const std::vector<Eigen::VectorXd> line{ joints(0), joints(10) };
  auto profile = createOverrideProfile();
  const CompositeInstruction sparse = runWithinLimits(line, profile);
  const double dt = 0.05;
  profile->upsample_dt = dt;
  const CompositeInstruction upsampled = runWithinLimits(line, profile);

  const Path path(std::list<Eigen::VectorXd>(line.begin(), line.end()), profile->path_tolerance);
  const Trajectory trajectory(path, Eigen::VectorXd::Ones(6), Eigen::VectorXd::Ones(6));
  for (bool quintic : { false, true })
  {
    const InterpolationError before = interpolationError(sparse, trajectory, quintic);
    const InterpolationError after = interpolationError(upsampled, trajectory, quintic);
    EXPECT_GT(before.speed, quintic ? 1.05 : 1.3) << quintic;
    EXPECT_LT(after.speed, 1.01) << quintic;
    EXPECT_LT(after.position, 1e-3 * before.position) << quintic;

    // The cubic is exact where the acceleration is constant, and strays most in an interval holding a jump in it, here
    // by the acceleration limit: by at most 0.01615 times the jump times the interval squared
    if (!quintic)
    {
      EXPECT_LT(after.position, 0.0162 * dt * dt);
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, computeUpsamplesToAWaypointCount)  // NOLINT
{
  std::vector<Eigen::VectorXd> zigzag;
  zigzag.reserve(12);
  for (int i = 0; i < 12; ++i)
    zigzag.push_back(joints(0.25 * i, (i % 2) * 0.05));
  auto profile = createOverrideProfile();
  const CompositeInstruction sparse = runWithinLimits(zigzag, profile);
  ASSERT_EQ(sparse.flatten(moveFilter).size(), 12);

  profile->upsample_num_waypoints = 31;
  const CompositeInstruction upsampled = runWithinLimits(zigzag, profile);
  EXPECT_EQ(upsampled.flatten(moveFilter).size(), 31);

  // Inserted where the waypoints are furthest apart in time
  const auto sparse_times = moveTimes(sparse);
  std::vector<double> intervals;
  for (std::size_t i = 1; i < sparse_times.size(); ++i)
    intervals.push_back(sparse_times[i] - sparse_times[i - 1]);
  const auto times = moveTimes(upsampled);
  double longest{ 0 };
  for (std::size_t i = 1; i < times.size(); ++i)
    longest = std::max(longest, times[i] - times[i - 1]);
  const double shortest = shortestLongestPart(intervals, 30);
  EXPECT_NEAR(longest, shortest, 1e-12 * shortest);

  // No more than the waypoints kept inserts none
  for (int num_waypoints : { 1, 5, 12 })
  {
    profile->upsample_num_waypoints = num_waypoints;
    const CompositeInstruction same = runWithinLimits(zigzag, profile);
    ASSERT_EQ(same.flatten(moveFilter).size(), 12) << num_waypoints;
    for (std::size_t i = 0; i < 12; ++i)
    {
      expectSameBits(waypointAt(same, i).getTime(), waypointAt(sparse, i).getTime());
      expectSameBits(waypointAt(same, i).getPosition(), waypointAt(sparse, i).getPosition());
      expectSameBits(waypointAt(same, i).getVelocity(), waypointAt(sparse, i).getVelocity());
      expectSameBits(waypointAt(same, i).getAcceleration(), waypointAt(sparse, i).getAcceleration());
    }
  }

  // A stop where the path turns back is counted once, and stays at rest
  profile->upsample_num_waypoints = 11;
  const CompositeInstruction turn = runWithinLimits({ joints(0), joints(1), joints(0) }, profile);
  ASSERT_EQ(turn.flatten(moveFilter).size(), 11);
  std::size_t stop{ 0 };
  for (std::size_t i = 1; i + 1 < 11; ++i)
  {
    if (waypointAt(turn, i).getVelocity().isZero(0.0))
    {
      EXPECT_EQ(stop, 0) << i;
      stop = i;
    }
  }
  EXPECT_GT(stop, 1);
  EXPECT_LT(stop, 9);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, upsampledWaypointsKeepTheProgramsStructure)  // NOLINT
{
  auto profile = createOverrideProfile();
  profile->upsample_dt = 0.1;

  // I/O between two composites, a repeat, and a move with a parent, an effort and its own profile, first in its
  // composite
  CompositeInstruction program;
  CompositeInstruction first;
  first.push_back(joint1Move(0));
  first.push_back(joint1Move(1));
  first.push_back(joint1Move(1.0005));
  program.push_back(first);
  program.push_back(SetDigitalInstruction("io", 0, true));
  CompositeInstruction second;
  MoveInstruction linear = joint1Move(2, 0.5);
  linear.setMoveType(MoveInstructionType::LINEAR);
  linear.setProfile("linear_profile");
  const boost::uuids::uuid parent = MoveInstruction(StateWaypoint(), MoveInstructionType::FREESPACE).getUUID();
  linear.setParentUUID(parent);
  linear.getWaypoint().as<StateWaypointPoly>().setEffort(Eigen::VectorXd::Ones(6));
  linear.getWaypoint().setName("approach");
  second.push_back(linear);
  second.push_back(joint1Move(3, 0.5));
  program.push_back(second);
  const auto input = moveUUIDs(program);

  ASSERT_TRUE(computeWithOverrideProfile(program, profile));
  expectTimedFromRestToRest(program);
  ASSERT_EQ(program.size(), 3);
  ASSERT_TRUE(!program[1].isMoveInstruction() && !program[1].isCompositeInstruction());

  // The I/O still follows the waypoint at 1, the last move of the first composite; the repeat is gone
  const auto& first_out = program[0].as<CompositeInstruction>();
  const auto& last_of_first = first_out.back().as<MoveInstructionPoly>();
  EXPECT_EQ(last_of_first.getUUID(), input[1]);
  EXPECT_GT(first_out.size(), 2);

  // The second composite starts with copies of its first move, then the move itself
  const auto& second_out = program[2].as<CompositeInstruction>();
  std::size_t copies{ 0 };
  for (const auto& instruction : second_out)
  {
    const auto& move = instruction.as<MoveInstructionPoly>();
    if (move.getUUID() == input[3])
      break;
    ++copies;
    EXPECT_EQ(move.getProfile(), "linear_profile");
    EXPECT_TRUE(move.isLinear());
    EXPECT_EQ(move.getParentUUID(), parent);
    EXPECT_EQ(move.getWaypoint().as<StateWaypointPoly>().getEffort().size(), 0);
    EXPECT_EQ(move.getWaypoint().getName(), "approach");
  }
  EXPECT_GT(copies, 0);
  EXPECT_LT(copies, second_out.size());

  // Every move has its own UUID; a copy of a move without a parent takes it as the parent
  const auto output = moveUUIDs(program);
  std::set<boost::uuids::uuid> unique(output.begin(), output.end());
  EXPECT_EQ(unique.size(), output.size());
  for (const auto& instruction : first_out)
  {
    const auto& move = instruction.as<MoveInstructionPoly>();
    if (move.getUUID() != input[0] && move.getUUID() != input[1])
    {
      EXPECT_EQ(move.getParentUUID(), input[1]);
    }
  }

  // The goal replaces the run before it, and the copies before it are of the goal
  CompositeInstruction swapped = joint1Program({ 0, 1, 1.0005 });
  const auto swapped_input = moveUUIDs(swapped);
  ASSERT_TRUE(computeWithOverrideProfile(swapped, profile));
  const auto swapped_output = moveUUIDs(swapped);
  ASSERT_GT(swapped_output.size(), 2);
  EXPECT_EQ(swapped_output.front(), swapped_input[0]);
  EXPECT_EQ(swapped_output.back(), swapped_input[2]);
  const auto swapped_moves = swapped.flatten(moveFilter);
  for (std::size_t i = 1; i + 1 < swapped_moves.size(); ++i)
    EXPECT_EQ(swapped_moves[i].get().as<MoveInstructionPoly>().getParentUUID(), swapped_input[2]);
  EXPECT_DOUBLE_EQ(joint1Positions(swapped).back(), 1.0005);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, upsampledWaypointsFollowEachPiece)  // NOLINT
{
  // Out and back, starting and ending in motion: two pieces, the first starting at 0.5 and the second ending at it
  auto profile = createOverrideProfile();
  profile->use_start_velocity = true;
  profile->use_end_velocity = true;
  profile->upsample_dt = 0.05;
  CompositeInstruction program = programOf({ joints(0), joints(1), joints(0) });
  program.front().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().setVelocity(joints(0.5));
  program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().setVelocity(joints(-0.5));
  ASSERT_TRUE(computeWithOverrideProfile(program, profile));
  test_suite::expectTimesStrictlyIncreasing(program);
  test_suite::expectVelocitiesWithinLimits(program, Eigen::VectorXd::Ones(6));
  test_suite::expectAccelerationsWithinLimits(program, Eigen::VectorXd::Ones(6));

  const Path out(std::list<Eigen::VectorXd>{ joints(0), joints(1) }, profile->path_tolerance);
  const Path back(std::list<Eigen::VectorXd>{ joints(1), joints(0) }, profile->path_tolerance);
  const Trajectory first(out, Eigen::VectorXd::Ones(6), Eigen::VectorXd::Ones(6), 0.001, 0.5, 0.0);
  const Trajectory second(back, Eigen::VectorXd::Ones(6), Eigen::VectorXd::Ones(6), 0.001, 0.0, 0.5);
  const double cut = first.getDuration();

  // Each inserted waypoint is read from its piece, the second at its own time
  const auto times = moveTimes(program);
  std::size_t before_cut{ 0 };
  std::size_t after_cut{ 0 };
  for (std::size_t i = 1; i + 1 < times.size(); ++i)
  {
    const auto& waypoint = waypointAt(program, i);
    if (times[i] == cut)
    {
      EXPECT_TRUE(waypoint.getVelocity().isZero(0.0));
      continue;
    }
    const bool in_first = times[i] < cut;
    (in_first ? before_cut : after_cut)++;
    const Trajectory& piece = in_first ? first : second;
    const PathData data = piece.getPathData(in_first ? times[i] : times[i] - cut);
    expectSameBits(waypoint.getPosition(), piece.getPosition(data));
    expectSameBits(waypoint.getVelocity(), piece.getVelocity(data));
    expectSameBits(waypoint.getAcceleration(), piece.getAcceleration(data));
  }
  EXPECT_GT(before_cut, 1);
  EXPECT_GT(after_cut, 1);
  expectSameBits(times.back(), cut + second.getDuration());
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, invalidUpsamplingIsRejected)  // NOLINT
{
  for (double dt : { -0.1, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity() })
    expectComputeError([dt](auto& p) { p.upsample_dt = dt; }, "upsample dt");
  expectComputeError([](auto& p) { p.upsample_num_waypoints = -1; }, "upsample number of waypoints");
  expectComputeError(
      [](auto& p) {
        p.upsample_dt = 0.1;
        p.upsample_num_waypoints = 10;
      },
      "not both");

  // Checked even when nothing moves
  auto negative = createOverrideProfile();
  negative->upsample_num_waypoints = -1;
  CompositeInstruction still = joint1Program({ 0 });
  EXPECT_ANY_THROW(computeWithOverrideProfile(still, negative));

  // A huge interval inserts none; one too short to tell the times apart fails, leaving the waypoints as they were
  auto huge = createOverrideProfile();
  const CompositeInstruction sparse = runWithinLimits({ joints(0), joints(1) }, huge);
  huge->upsample_dt = std::numeric_limits<double>::max();
  const CompositeInstruction unsplit = runWithinLimits({ joints(0), joints(1) }, huge);
  ASSERT_EQ(unsplit.flatten(moveFilter).size(), 2);
  expectSameBits(waypointAt(unsplit, 1).getTime(), waypointAt(sparse, 1).getTime());

  auto tiny = createOverrideProfile();
  tiny->upsample_dt = 1e-300;
  CompositeInstruction failing = programOf({ joints(0), joints(1) });
  const CompositeInstruction before = failing;
  EXPECT_FALSE(computeWithOverrideProfile(failing, tiny));
  EXPECT_EQ(failing.flatten(moveFilter).size(), 2);
  for (std::size_t i = 0; i < 2; ++i)
  {
    expectSameBits(waypointAt(failing, i).getTime(), waypointAt(before, i).getTime());
    expectSameBits(waypointAt(failing, i).getVelocity(), waypointAt(before, i).getVelocity());
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathSplitsABlendBetweenDifferingFactors)  // NOLINT
{
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) };
  const Path path(corner, 0.1, { {}, { 1.0, 1.0 }, { 0.5, 0.25 } });
  const double middle = path.getMapping()[1];
  EXPECT_EQ(path.getLimitScale(0.1), (LimitScale{ 1.0, 1.0 }));                          // line into waypoint 1
  EXPECT_EQ(path.getLimitScale(std::nextafter(middle, 0.0)), (LimitScale{ 1.0, 1.0 }));  // half before it
  EXPECT_EQ(path.getLimitScale(middle), (LimitScale{ 0.5, 0.25 }));                      // half after it
  EXPECT_EQ(path.getLimitScale(path.getLength() - 0.01), (LimitScale{ 0.5, 0.25 }));     // line into waypoint 2
  const std::vector<double>& ends = path.getSegmentEnds();
  ASSERT_EQ(ends.size(), std::size_t{ 3 });
  EXPECT_FALSE(path.isLimitStep(ends[0]));
  expectSameBits(ends[1], middle);
  EXPECT_TRUE(path.isLimitStep(middle));
  EXPECT_FALSE(path.isLimitStep(ends[2]));
  // A blend of zero length, at collinear waypoints, is left out: the factors step where the lines meet
  const std::list<Eigen::VectorXd> collinear{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(2, 0) };
  const Path straight(collinear, 0.1, { {}, { 1.0, 1.0 }, { 0.5, 0.25 } });
  ASSERT_EQ(straight.getSegmentEnds().size(), std::size_t{ 1 });
  EXPECT_TRUE(straight.isLimitStep(straight.getMapping()[1]));
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathSplitsABlendAtItsNextVelocityLimitStep)  // NOLINT
{
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) };
  const Path split(corner, 0.1, { {}, { 1.0, 1.0 }, { 0.5, 0.25 } });
  const double middle = split.getMapping()[1];
  expectSameBits(split.getNextVelocityLimitStep(0.0), middle);
  expectSameBits(split.getNextVelocityLimitStep(std::nextafter(middle, 0.0)), middle);
  EXPECT_EQ(split.getNextVelocityLimitStep(middle), std::numeric_limits<double>::infinity());
  const Path equal(corner, 0.1, { {}, { 0.5, 1.0 }, { 0.5, 0.25 } });
  EXPECT_TRUE(equal.isLimitStep(equal.getMapping()[1]));
  EXPECT_EQ(equal.getNextVelocityLimitStep(0.0), std::numeric_limits<double>::infinity());
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathKeepsABlendWholeBetweenEqualFactors)  // NOLINT
{
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) };
  const Path slow(corner, 0.1, { {}, { 0.5, 0.25 }, { 0.5, 0.25 } });
  EXPECT_EQ(slow.getSegmentEnds().size(), std::size_t{ 2 });
  for (const auto& [s, discontinuity] : slow.getSwitchingPoints())
    EXPECT_FALSE(slow.isLimitStep(s)) << s;
  // Factors of 1 throughout build the path an empty list builds
  const Path scaled(corner, 0.1, { {}, { 1.0, 1.0 }, { 1.0, 1.0 } });
  const Path plain(corner, 0.1);
  EXPECT_EQ(scaled.getSwitchingPoints(), plain.getSwitchingPoints());
  expectSameBits(scaled.getLength(), plain.getLength());
  for (int i = 0; i < 50; ++i)
  {
    const double s = plain.getLength() * i / 49.0;
    expectSameBits(scaled.getConfig(s), plain.getConfig(s));
    expectSameBits(scaled.getTangent(s), plain.getTangent(s));
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, splitBlendHalvesMatchTheWholeArc)  // NOLINT
{
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector3d(0, 0, 0),
                                           Eigen::Vector3d(1, 0.2, 0.1),
                                           Eigen::Vector3d(1.3, 1, -0.4) };
  const Path whole(corner, 0.1);
  const Path split(corner, 0.1, { {}, { 1.0, 1.0 }, { 0.5, 0.25 } });
  const double start = whole.getSegmentEnds()[0];
  const double end = whole.getSegmentEnds()[1];
  // The end itself is a segment end of both paths, each placed by its own sum of segment lengths
  for (int i = 0; i < 100; ++i)
  {
    const double s = start + ((end - start) * i / 100.0);
    EXPECT_LT((split.getConfig(s) - whole.getConfig(s)).norm(), 1e-12) << s;
    EXPECT_LT((split.getTangent(s) - whole.getTangent(s)).norm(), 1e-12) << s;
    EXPECT_LT((split.getCurvature(s) - whole.getCurvature(s)).norm(), 1e-12) << s;
  }
  const auto pointsOf = [](const Path& path, bool discontinuity) {
    std::vector<double> points;
    for (const auto& [s, is_discontinuity] : path.getSwitchingPoints())
    {
      if (is_discontinuity == discontinuity)
        points.push_back(s);
    }
    return points;
  };
  const auto expectNear = [](const std::vector<double>& actual, const std::vector<double>& expected) {
    ASSERT_EQ(actual.size(), expected.size());
    for (std::size_t i = 0; i < actual.size(); ++i)
      EXPECT_NEAR(actual[i], expected[i], 1e-12) << i;
  };
  expectNear(pointsOf(split, false), pointsOf(whole, false));
  std::vector<double> ends = pointsOf(whole, true);
  ends.push_back(split.getMapping()[1]);
  std::sort(ends.begin(), ends.end());
  expectNear(pointsOf(split, true), ends);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, copiedPathKeepsTheSplit)  // NOLINT
{
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) };
  const Path split(corner, 0.1, { {}, { 1.0, 1.0 }, { 0.5, 0.25 } });
  const Path copy(split);  // NOLINT(performance-unnecessary-copy-initialization)
  const std::vector<double>& ends = split.getSegmentEnds();
  const double middle = split.getMapping()[1];
  for (const double s : { middle, std::nextafter(middle, 0.0), 0.5 * (ends[0] + middle), 0.5 * (middle + ends[2]) })
  {
    SCOPED_TRACE(s);
    expectSameBits(copy.getConfig(s), split.getConfig(s));
    expectSameBits(copy.getTangent(s), split.getTangent(s));
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathWithoutScalesHasNoLimitSteps)  // NOLINT
{
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) };
  const Path path(corner, 0.1);
  for (const auto& [s, discontinuity] : path.getSwitchingPoints())
    EXPECT_FALSE(path.isLimitStep(s));
  EXPECT_EQ(path.getLimitScale(0.5), LimitScale{});
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, pathRejectsBadScales)  // NOLINT
{
  const std::list<Eigen::VectorXd> line{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0) };
  EXPECT_THROW(Path(line, 0.1, { {}, {}, {} }), std::invalid_argument);
  for (double bad : { 0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity() })
  {
    EXPECT_THROW(Path(line, 0.1, { {}, { bad, 1.0 } }), std::invalid_argument) << bad;
    EXPECT_THROW(Path(line, 0.1, { {}, { 1.0, bad } }), std::invalid_argument) << bad;
  }
  EXPECT_NO_THROW(Path(line, 0.1, { { 0.0, 0.0 }, {} }));  // entry 0 is ignored
}

namespace
{
/**
 * @brief The worst joint velocity |f'(s)| s' at a sample every 1e-4 s, divided by the limit there, max_velocity scaled
 * by the path's local velocity factor
 */
double worstVelocity(const Path& path, const Trajectory& trajectory, const Eigen::VectorXd& max_velocity)
{
  double worst{ 0 };
  for (int i = 0; i * 1e-4 <= trajectory.getDuration(); ++i)
  {
    const PathData data = trajectory.getPathData(i * 1e-4);
    const Eigen::VectorXd limit = max_velocity * path.getLimitScale(data.path_pos).velocity;
    worst = std::max(worst, trajectory.getVelocity(data).cwiseAbs().cwiseQuotient(limit).maxCoeff());
  }
  return worst;
}

/** @brief Expect a valid trajectory along the path, within the limits scaled by the path's factors */
void expectWithinScaledLimits(const Path& path,
                              const Eigen::VectorXd& max_velocity,
                              const Eigen::VectorXd& max_acceleration,
                              double time_step = 0.001)
{
  const Trajectory trajectory(path, max_velocity, max_acceleration, time_step);
  ASSERT_TRUE(trajectory.isValid());
  EXPECT_LT(worstAccelerationInSteps(path, trajectory, max_acceleration, time_step), 1.05);
  EXPECT_LT(worstVelocity(path, trajectory, max_velocity), 1.0 + 1e-4);
}
}  // namespace

TEST_F(TimeOptimalTrajectoryGenerationUnit, motionChangesSpeedAtASlowerStretch)  // NOLINT
{
  // Into the slower stretch: accelerate to 1, cruise, brake to 0.5 by s = 1, cruise at 0.5, brake at 0.5: 1 + 0.125 +
  // 0.5 + 1.5 + 1 s. Out of it: accelerate to 0.5 at 0.5, cruise at 0.5, accelerate to 1 from s = 1, cruise, brake: 1 +
  // 1.5 + 0.5 + 0.125 + 1 s
  const std::list<Eigen::VectorXd> collinear{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(2, 0) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  const LimitScale full{ 1.0, 1.0 };
  const LimitScale half{ 0.5, 0.5 };
  for (const bool into_slower : { true, false })
  {
    SCOPED_TRACE(into_slower ? "into the slower stretch" : "out of the slower stretch");
    const Path path(collinear, 0.1, { {}, into_slower ? full : half, into_slower ? half : full });
    const Trajectory trajectory(path, v, a);
    ASSERT_TRUE(trajectory.isValid());
    EXPECT_NEAR(trajectory.getDuration(), 4.125, 5e-3);
    EXPECT_NEAR(trajectory.getPathData(trajectory.getTime(1.0)).path_vel, 0.5, 1e-3);
    EXPECT_LT(worstAccelerationInSteps(path, trajectory, a, 0.001), 1.05);
    EXPECT_LT(worstVelocity(path, trajectory, v), 1.0 + 1e-4);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, slowerBlendKeepsItsLimits)  // NOLINT
{
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  const Path path(corner, 0.1, { {}, { 1.0, 1.0 }, { 0.5, 0.5 } });
  expectWithinScaledLimits(path, v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, slowerBlendUnderTheVelocityCurveKeepsItsLimits)  // NOLINT
{
  // The velocity curve is the lower one and rises from the blend's middle, at first order, so the step down must be
  // read exactly at the middle, where it is within the velocity limit
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(1.2, 1.1), Eigen::Vector2d(1, 0.3), Eigen::Vector2d(0, 0) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(100, 100);
  const Path path(corner, 0.1, { {}, { 1.0, 1.0 }, { 0.5, 0.5 } });
  expectWithinScaledLimits(path, v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, splitBlendAtAJointReversalKeepsItsLimits)  // NOLINT
{
  // Joint 2 reverses at the corner, so its tangent is zero at or near the blend's middle, where the factors step
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  // At 0.8 the velocity factor steps where the acceleration curve is the lower one on both sides, so the limit curve
  // does not step at the middle and the zero tangent there decides the switching point. Offsets of 3e-5 and 4.5e-5 put
  // the zero tangent about 1.8e-6 and 2.7e-6 from the middle, within the 3e-6 that unconfined reads reach, far beyond
  // rounding of the step: a switching point of its own
  const std::vector<std::pair<LimitScale, LimitScale>> pairs{
    { { 1.0, 1.0 }, { 0.3, 0.3 } }, { { 0.3, 0.3 }, { 1.0, 1.0 } }, { { 1.0, 0.3 }, { 1.0, 1.0 } },
    { { 0.3, 1.0 }, { 1.0, 1.0 } }, { { 1.0, 1.0 }, { 0.8, 1.0 } }, { { 0.8, 1.0 }, { 1.0, 1.0 } }
  };
  for (const double e : { 0.0, 1e-12, 1e-9, 1e-6, -1e-6, 3e-5, -3e-5, 4.5e-5, -4.5e-5 })
  {
    const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 1), Eigen::Vector2d(2, e) };
    for (const auto& [into, out] : pairs)
    {
      SCOPED_TRACE("offset " + std::to_string(e) + ", factors " + std::to_string(into.velocity) + " " +
                   std::to_string(into.acceleration) + " into, " + std::to_string(out.velocity) + " " +
                   std::to_string(out.acceleration) + " out");
      expectWithinScaledLimits(Path(corner, 0.1, { {}, into, out }), v, a);
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, firstStepsFromASwitchingPointDoNotTurnBack)  // NOLINT
{
  // Both blends are so tight that a step at the bound at the join, from the switching velocity there, would come to
  // rest and turn back within one time step.
  // The only acceleration the blend admits at the limit curve's value turns the forward step back
  const std::list<Eigen::VectorXd> onto_blend{
    Eigen::Vector3d(0, 0, 0),
    Eigen::Vector3d(-0.034591204110150847, -0.0032232364548325171, 0.00030796935850594932),
    Eigen::Vector3d(-0.039398210868890345, -0.0084773045883316505, 0.0044440589964735806)
  };
  const Eigen::Vector3d onto_blend_v(0.71205953686455681, 2.3611804274798298, 6.2243452634428111);
  const Eigen::Vector3d onto_blend_a(74.687946464223046, 23.865292780554707, 0.62335203058965383);
  const Path onto_blend_path(onto_blend, 6.5805621732551779e-05);
  const Trajectory onto_blend_trajectory(onto_blend_path, onto_blend_v, onto_blend_a);
  ASSERT_TRUE(onto_blend_trajectory.isValid());
  EXPECT_LT(worstAccelerationInSteps(onto_blend_path, onto_blend_trajectory, onto_blend_a, 0.001), 1.05);

  // At the middle of a split blend the bound at the start opposite to the extreme turns the step back, at low
  // velocities across the join, where the bounds differ. Both passes can leave the join moving, so the trajectory does
  // not come to rest there
  const std::list<Eigen::VectorXd> split_blend{
    Eigen::Vector3d(0, 0, 0),
    Eigen::Vector3d(-0.29086013266369204, 0.29457241451020622, 0.062530500456500701),
    Eigen::Vector3d(0.021753470411913889, 0.44300298508370251, 0.038683046248726691)
  };
  const Eigen::Vector3d split_blend_v(1.3844979701237863, 0.53496961078444538, 1.3396756261501888);
  const Eigen::Vector3d split_blend_a(28.988514458973643, 220.42947554120488, 13.296010858017377);
  const Path split_blend_path(split_blend, 7.6789662977202501e-05, { { 0.5, 0.7 }, { 0.2, 0.7 }, { 0.2, 0.2 } });
  const Trajectory split_blend_trajectory(split_blend_path, split_blend_v, split_blend_a);
  ASSERT_TRUE(split_blend_trajectory.isValid());
  EXPECT_LT(worstAccelerationInSteps(split_blend_path, split_blend_trajectory, split_blend_a, 0.001), 1.05);
  for (const double s : split_blend_path.getSegmentEnds())
  {
    if (split_blend_path.isLimitStep(s))
    {
      EXPECT_GT(split_blend_trajectory.getPathData(split_blend_trajectory.getTime(s)).path_vel, 0.03);
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, shortSplitBlendKeepsItsLimits)  // NOLINT
{
  // Halves of about 9e-5 and 4e-6, a few times the distance the step rule reads at on each side of a step. Blends this
  // tight overshoot the acceleration limit within an integration step whether split or not, so the split blend's
  // overshoot is held to the order of the worse of the two whole blends that take either motion's factors, not to
  // their value: where one step covers a large part of the blend, the overshoot inside a step depends on where the
  // steps fall, plus 1e-4 for whole blends that do not overshoot. It stays under 5% in any case
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  const LimitScale full{ 1.0, 1.0 };
  const LimitScale slow{ 0.3, 0.3 };
  for (const double max_deviation : { 5e-5, 2e-6 })
  {
    const auto worstAcceleration = [&](const std::vector<LimitScale>& scales) {
      const Path path(corner, max_deviation, scales);
      const Trajectory trajectory(path, v, a);
      EXPECT_TRUE(trajectory.isValid());
      EXPECT_LT(worstVelocity(path, trajectory, v), 1.0 + 1e-4);
      return worstAccelerationInSteps(path, trajectory, a, 0.001);
    };
    const double whole = std::max(worstAcceleration({ {}, full, full }), worstAcceleration({ {}, slow, slow }));
    for (const bool into_slower : { true, false })
    {
      SCOPED_TRACE("deviation " + std::to_string(max_deviation) + (into_slower ? ", into slower" : ", out of slower"));
      const double split = worstAcceleration({ {}, into_slower ? full : slow, into_slower ? slow : full });
      EXPECT_LE(split - 1, (2 * std::max(whole - 1, 0.0)) + 1e-4);
      EXPECT_LT(split, 1.05);
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, splitBlendNextToAJointReversalKeepsItsLimits)  // NOLINT
{
  // At the last corner the acceleration factor steps down at the blend's middle, and a joint's tangent vanishes 1e-6
  // after it, closer than the step's one-sided reads: the limit curve dips there below its value at the step
  const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0),
                                              Eigen::Vector2d(-0.12802250938897411, -0.33684847817900493),
                                              Eigen::Vector2d(-0.31918368877327752, -0.46213911916478634),
                                              Eigen::Vector2d(0.029203921867286098, -0.71355266567019926),
                                              Eigen::Vector2d(0.37210837101963906, -1.0641058960157295),
                                              Eigen::Vector2d(0.10234116099057144, -0.98793562815995628),
                                              Eigen::Vector2d(0.47680226596126235, -1.0305640072424909),
                                              Eigen::Vector2d(0.27412916326751713, -1.0537958002502994) };
  const std::vector<LimitScale> scales{ { 0.7, 0.7 },  { 1.0, 1.0 },  { 0.35, 0.2 }, { 0.2, 1.0 },
                                        { 0.35, 0.7 }, { 0.35, 0.2 }, { 0.2, 0.7 },  { 0.5, 0.2 } };
  const Eigen::Vector2d v(1.0778911135329494, 1.3174078474506425);
  const Eigen::Vector2d a(1.4043597733083164, 1.2570481135311531);
  expectWithinScaledLimits(Path(waypoints, 0.02, scales), v, a, 0.0005);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit,
       splitBlendAtAJointReversalWithinRoundingOfItsMiddleKeepsItsLimits)  // NOLINT
{
  // A joint reverses at the third waypoint, and the switching point where its tangent vanishes, at the blend's middle,
  // lies one ulp before the split there rather than on it: within rounding of the limit step there, so it is that step.
  // In the first program both factors step there, and at deviation 0.02 the zero tangent rounds onto the split, leaving
  // no point of its own, while the one at the sixth waypoint lies one ulp before its split. In the second only the
  // velocity factor steps there, and the acceleration curve binds on both sides, whose values differ by rounding
  {
    SCOPED_TRACE("factors step at the reversal");
    const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0),
                                                Eigen::Vector2d(-0.055880438279025627, 0.066128071642493499),
                                                Eigen::Vector2d(-0.11176087655805125, 0),
                                                Eigen::Vector2d(-0.055880438279025627, -0.066128071642493499),
                                                Eigen::Vector2d(-0.11176087655805125, -0.132256143284987),
                                                Eigen::Vector2d(-0.055880438279025627, -0.19838421492748048),
                                                Eigen::Vector2d(0, -0.13225614328498697) };
    const std::vector<LimitScale> scales{ { 1, 0.5 },   { 1, 0.35 },    { 1, 0.2 }, { 0.7, 1 },
                                          { 0.7, 0.7 }, { 0.35, 0.35 }, { 1, 0.5 } };
    const Eigen::Vector2d v(1.0589185511777819, 0.69953891903170673);
    const Eigen::Vector2d a(1.1202867073325165, 0.93683356541020568);
    expectWithinScaledLimits(Path(waypoints, 0.1, scales), v, a);
    expectWithinScaledLimits(Path(waypoints, 0.02, scales), v, a, 0.0005);
  }
  {
    SCOPED_TRACE("velocity factor steps down at the reversal");
    const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0),
                                                Eigen::Vector2d(-0.35233591004619219, 0.26511540020652868),
                                                Eigen::Vector2d(-0.70467182009238438, 0),
                                                Eigen::Vector2d(-1.0570077301385765, 0.26511540020652868),
                                                Eigen::Vector2d(-0.70467182009238427, 0.53023080041305737),
                                                Eigen::Vector2d(-1.0570077301385765, 0.79534620061958605) };
    const std::vector<LimitScale> scales{ { 0.35, 1 },   { 0.2, 1 },  { 0.7, 0.2 },
                                          { 0.35, 0.2 }, { 0.35, 1 }, { 0.2, 0.2 } };
    const Eigen::Vector2d v(0.93912239509380191, 1.013420606535796);
    const Eigen::Vector2d a(1.066214475925906, 1.2592359651942995);
    expectWithinScaledLimits(Path(waypoints, 0.1, scales), v, a);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, splitBlendWithAJointReversalJustPastItsMiddleKeepsItsLimits)  // NOLINT
{
  // Joint 2 reverses 2e-6 past the blend's middle, far beyond rounding of the step there, so its zero tangent is a
  // switching point of its own. The velocity curve binds before the middle, and after it the acceleration curve, 1.4e-6
  // above the velocity curve's value there, which it approaches to 1.2e-7 at the zero tangent. The forward pass reaches
  // the step on the velocity curve and hits the limit curve between the step and the zero tangent, from where the next
  // switching point is searched
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 1), Eigen::Vector2d(2, 3.3e-5) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  expectWithinScaledLimits(Path(corner, 0.1, { {}, { 0.3, 1.0 }, { 1.0, 0.372782 } }), v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit,
       splitBlendWithAJointReversalWithinTheReadDistancePastItsMiddleKeepsItsLimits)  // NOLINT
{
  // Joint 2 reverses 6e-7 past the blend's middle, closer to the limit step there than the 1e-6 a switching point's
  // sides are read at but far beyond rounding of it, so its zero tangent is a switching point of its own, whose reads
  // and the step's stay between the two. The velocity limit curve binds before the middle and the acceleration limit
  // curve after it, 1.1e-6 higher at the step and dipping towards the zero tangent. The forward pass, on the velocity
  // limit curve, hits the limit curve at the step, and the zero tangent is the next switching point
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 1), Eigen::Vector2d(2, 1e-5) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  expectWithinScaledLimits(Path(corner, 0.1, { {}, { 0.3, 1.0 }, { 1.0, 0.3727908 } }), v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit,
       splitBlendWithAJointReversalWithinTheReadDistanceBeforeItsMiddleKeepsItsLimits)  // NOLINT
{
  // The same blend traversed the other way: joint 2 reverses 6e-7 before the middle, the acceleration limit curve binds
  // before it and the velocity limit curve after it. The zero tangent and then the step down are switching points of
  // their own, and the backward pass from the step meets the trajectory that leaves the zero tangent
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(2, 1e-5), Eigen::Vector2d(1, 1), Eigen::Vector2d(0, 0) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  expectWithinScaledLimits(Path(corner, 0.1, { {}, { 1.0, 0.3727908 }, { 0.3, 1.0 } }), v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, splitBlendWithTwoJointReversalsCloseTogetherKeepsItsLimits)  // NOLINT
{
  // Three joints reverse at the third waypoint, slightly apart: the zero tangents of joints 4 and 3 lie 1.4e-10 and
  // 2.7e-11 before the limit step at the blend's middle, that of joint 6 1.3e-8 past it. The limit curve falls from the
  // first to the second, its minimum, and rises after it: slopes read past the second would make the first a minimum
  // too, whose velocity lies above the curve between the two
  const std::list<Eigen::VectorXd> waypoints{ (Eigen::VectorXd(6) << 0, 0, 0, 0, 0, 0).finished(),
                                              (Eigen::VectorXd(6) << 0.080259409426682471,
                                               0.12475655927691172,
                                               -0.39681514430033821,
                                               -0.26889895195975966,
                                               -0.28825752537353627,
                                               -0.046944370869178756)
                                                  .finished(),
                                              (Eigen::VectorXd(6) << 0.16051881885336494,
                                               0.24951311855382344,
                                               -0.79363028860067641,
                                               3.9726000267137351e-12,
                                               7.6468276155594594e-12,
                                               -0.093888741738357512)
                                                  .finished(),
                                              (Eigen::VectorXd(6) << 0.24077822828004741,
                                               0.37426967783073517,
                                               -0.39681514476160273,
                                               -0.26889895195929503,
                                               0.28825752538882993,
                                               -0.046944377389787691)
                                                  .finished(),
                                              (Eigen::VectorXd(6) << 0.32103763770672988,
                                               0.24951393513385262,
                                               -0.79363031319178434,
                                               -7.8577699902382392e-12,
                                               1.9765805658877866e-08,
                                               -1.3041217869491639e-08)
                                                  .finished(),
                                              (Eigen::VectorXd(6) << 0.24077791115780581,
                                               0.37426967958784474,
                                               -0.39681514476321772,
                                               -0.26889895325322927,
                                               0.28825752538817007,
                                               0.046944351307351952)
                                                  .finished(),
                                              (Eigen::VectorXd(6) << 0.16051818460888173,
                                               0.49902542404183686,
                                               -0.79363079343557208,
                                               -0.53779790649860071,
                                               0.57651503101053447,
                                               0.093888715655921773)
                                                  .finished() };
  const std::vector<LimitScale> scales{ { 1, 0.7 }, { 0.7, 0.7 },  { 0.2, 1 },  { 0.7, 1 },
                                        { 1, 0.7 }, { 0.2, 0.35 }, { 0.2, 0.2 } };
  const Eigen::VectorXd v = (Eigen::VectorXd(6) << 0.59645405390754269,
                             1.3074939586982337,
                             0.55638863223035107,
                             1.247585131057511,
                             1.3282867559250477,
                             1.3254974794657546)
                                .finished();
  const Eigen::VectorXd a = (Eigen::VectorXd(6) << 1.499502759992009,
                             1.3134104102911974,
                             0.52056796263815275,
                             0.53646914750595165,
                             1.0512560731168272,
                             1.2509647708055203)
                                .finished();
  expectWithinScaledLimits(Path(waypoints, 0.1, scales), v, a);
  expectWithinScaledLimits(Path(waypoints, 0.02, scales), v, a, 0.0005);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, splitBlendWithAJointReversalSomeUlpsFromItsMiddleKeepsItsLimits)  // NOLINT
{
  // Joint 2 reverses at the second waypoint, its computed zero tangent 7 ulps before the limit step at the blend's
  // middle: too close for a slope read between the two to see any change, so the two are one switching point
  const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0),
                                              Eigen::Vector2d(0.35253947658119311, -0.077600888951626118),
                                              Eigen::Vector2d(0.70507895316238622, 0),
                                              Eigen::Vector2d(1.0576184297435793, -0.077600888951626118),
                                              Eigen::Vector2d(1.4101579063247724, 0),
                                              Eigen::Vector2d(1.7626973829059656, -0.077600888951626118) };
  const std::vector<LimitScale> scales{ { 1, 0.69999999999999996 },   { 0.69999999999999996, 0.5 },
                                        { 0.69999999999999996, 1 },   { 0.69999999999999996, 0.34999999999999998 },
                                        { 0.5, 0.34999999999999998 }, { 0.34999999999999998, 0.5 } };
  const Eigen::Vector2d v(1.0037376984565411, 0.7826518478568314);
  const Eigen::Vector2d a(1.3233669057508215, 0.90013863628103119);
  expectWithinScaledLimits(Path(waypoints, 0.1, scales), v, a);
  expectWithinScaledLimits(Path(waypoints, 0.02, scales), v, a, 0.0005);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit,
       splitBlendWithJointReversalsAResolvableDistanceFromItsMiddleKeepsItsLimits)  // NOLINT
{
  // Three joints reverse at the second waypoint: the zero tangent of joint 6 lies 2.5e-11 before the limit step at the
  // blend's middle, those of joints 4 and 5 5.6e-13 and 1.2e-12 past it. Slopes read between them resolve the limit
  // curve, so each is a switching point of its own; the one of joint 4 is the curve's minimum
  const std::list<Eigen::VectorXd> waypoints{ (Eigen::VectorXd(6) << 0, 0, 0, 0, 0, 0).finished(),
                                              (Eigen::VectorXd(6) << -0.1984233559610194,
                                               -0.20541819783159998,
                                               -0.13372738095835665,
                                               0.38329808759421297,
                                               0.20340279296723873,
                                               -0.10743751348060537)
                                                  .finished(),
                                              (Eigen::VectorXd(6) << -0.3968467119220388,
                                               -0.41083639566319996,
                                               -0.2674547619167133,
                                               -3.9797054540713361e-12,
                                               -8.5609297428845821e-13,
                                               2.9201308038295792e-11)
                                                  .finished(),
                                              (Eigen::VectorXd(6) << -0.59527006788305825,
                                               -0.20541828515957489,
                                               -0.13372737394581463,
                                               -0.38329808760217238,
                                               -0.20340279296895092,
                                               0.10743751353900799)
                                                  .finished() };
  const std::vector<LimitScale> scales{ { 1, 0.34999999999999998 },
                                        { 0.5, 0.34999999999999998 },
                                        { 0.34999999999999998, 0.34999999999999998 },
                                        { 0.69999999999999996, 1 } };
  const Eigen::VectorXd v = (Eigen::VectorXd(6) << 1.2606951826949739,
                             1.4324154341671829,
                             1.0974764949212461,
                             0.90389824553249032,
                             1.4888812281172989,
                             0.69516383395377024)
                                .finished();
  const Eigen::VectorXd a = (Eigen::VectorXd(6) << 0.99801361379670317,
                             1.1803838329978764,
                             1.0475829387534539,
                             0.93183448140483693,
                             0.57820286406811272,
                             0.58065045626091849)
                                .finished();
  expectWithinScaledLimits(Path(waypoints, 0.1, scales), v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, blendStartJustBeforeAJointReversalKeepsItsLimits)  // NOLINT
{
  // Joint 1 reverses at the second waypoint, its zero tangent 3.3e-7 past the start of the blend there, where the
  // curvature jumps. The zero tangent is the limit curve's minimum: slopes read at the blend's start past it would make
  // the start a switching point, at a velocity above that minimum
  const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0),
                                              Eigen::Vector2d(1.4607301563174247e-05, 0.060375467463909427),
                                              Eigen::Vector2d(-0.02481030554089152, -0.21679729650582413),
                                              Eigen::Vector2d(-0.08430558901381735, -0.24105079591545281) };
  const Eigen::Vector2d v(0.5916947063093021, 1.0980521353580248);
  const Eigen::Vector2d a(0.82704094602546385, 1.4149448908009759);
  expectWithinScaledLimits(Path(waypoints, 0.1), v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, velocitySwitchingPointJustShortOfAVelocityStepKeepsItsLimits)  // NOLINT
{
  // The slower side's velocity curve turns from a sink into a source closer to the blend's middle, where the
  // velocity factor steps up, than one step of the velocity switching point search
  {
    SCOPED_TRACE("velocity factor steps");
    const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0),
                                                Eigen::Vector2d(-0.017419798037533376, 0.30507155288638937),
                                                Eigen::Vector2d(-0.15532663583830097, 0.19917249639076295),
                                                Eigen::Vector2d(-0.15735088121009772, -0.16509327090833414),
                                                Eigen::Vector2d(-0.13313464200679981, -0.25716210722886756),
                                                Eigen::Vector2d(-0.077229118739062491, -0.56677247229580818),
                                                Eigen::Vector2d(-0.010972178471265789, -0.37159166805206284),
                                                Eigen::Vector2d(-0.26486403173301643, -0.47161790070220622) };
    const std::vector<LimitScale> scales{ { 1, 0.5 },   { 0.35, 0.5 }, { 0.2, 0.5 }, { 1, 0.5 },
                                          { 0.7, 0.5 }, { 0.35, 0.5 }, { 0.5, 0.5 }, { 0.7, 0.5 } };
    const Eigen::Vector2d v(1.0230839356217294, 1.4076020151369215);
    const Eigen::Vector2d a(1.2461629016736357, 1.1471574758044474);
    expectWithinScaledLimits(Path(waypoints, 0.1, scales), v, a);
  }
  {
    SCOPED_TRACE("both factors step");
    const std::list<Eigen::VectorXd> waypoints{ (Eigen::VectorXd(6) << 0, 0, 0, 0, 0, 0).finished(),
                                                (Eigen::VectorXd(6) << 0.19386471385121873,
                                                 -0.16939369303571114,
                                                 0.011355120988324252,
                                                 0.33309409182624006,
                                                 0.11586657712993711,
                                                 0.066410526339336681)
                                                    .finished(),
                                                (Eigen::VectorXd(6) << -0.030250050989255539,
                                                 -0.49974148525562767,
                                                 -0.15816203228100953,
                                                 0.25266931549348687,
                                                 0.017997007228280765,
                                                 0.45123905031836531)
                                                    .finished(),
                                                (Eigen::VectorXd(6) << -0.11606480709153852,
                                                 -0.89803655156952822,
                                                 -0.31460196346678559,
                                                 -0.071158406647475136,
                                                 -0.28833319782614875,
                                                 0.13979995258458378)
                                                    .finished(),
                                                (Eigen::VectorXd(6) << 0.11358595725471879,
                                                 -1.2539728044528009,
                                                 -0.26256200988695066,
                                                 -0.10456091092993611,
                                                 0.041098010197547608,
                                                 -0.2439865759246943)
                                                    .finished(),
                                                (Eigen::VectorXd(6) << -0.16816127462613809,
                                                 -1.1018018939227407,
                                                 -0.037705333575150629,
                                                 -0.059092660045360082,
                                                 -0.32556004442863906,
                                                 -0.11393198079508055)
                                                    .finished(),
                                                (Eigen::VectorXd(6) << -0.32535947047626057,
                                                 -1.1362879670745709,
                                                 -0.0083078046833906551,
                                                 -0.43637324183219756,
                                                 0.049756299226387024,
                                                 0.23101517708866004)
                                                    .finished() };
    const std::vector<LimitScale> scales{
      { 0.34999999999999998, 0.34999999999999998 }, { 0.5, 0.5 }, { 1, 1 }, { 0.5, 0.5 },
      { 0.69999999999999996, 0.69999999999999996 }, { 0.5, 0.5 }, { 1, 1 }
    };
    const Eigen::VectorXd v = (Eigen::VectorXd(6) << 0.58088180060929484,
                               0.51807199436603968,
                               1.4780758055244962,
                               0.978484661645316,
                               0.64327042710059823,
                               1.0422229043841416)
                                  .finished();
    const Eigen::VectorXd a = (Eigen::VectorXd(6) << 1.1041469292638264,
                               1.0216234137461631,
                               1.26073740794523,
                               0.97187283428269389,
                               1.4706855607180063,
                               1.2494234517481151)
                                  .finished();
    expectWithinScaledLimits(Path(waypoints, 0.1, scales), v, a);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, splitBlendWithOneFactorSteppingKeepsItsLimits)  // NOLINT
{
  // At the higher acceleration limit the velocity curve is the lower one at the blend's middle
  const std::vector<std::pair<LimitScale, LimitScale>> pairs{ { { 0.3, 1.0 }, { 1.0, 1.0 } },
                                                              { { 1.0, 1.0 }, { 0.3, 1.0 } },
                                                              { { 1.0, 0.3 }, { 1.0, 1.0 } },
                                                              { { 1.0, 1.0 }, { 1.0, 0.3 } } };
  const std::list<Eigen::VectorXd> square{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) };
  const std::list<Eigen::VectorXd> skew{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0.3), Eigen::Vector2d(1.2, 1.1) };
  const Eigen::Vector2d v(1, 1);
  for (const auto& [corner, max_acceleration] : { std::make_pair(square, 1.0), std::make_pair(skew, 100.0) })
  {
    for (const auto& [into, out] : pairs)
    {
      SCOPED_TRACE("acceleration " + std::to_string(max_acceleration) + ", factors " + std::to_string(into.velocity) +
                   " " + std::to_string(into.acceleration) + " into, " + std::to_string(out.velocity) + " " +
                   std::to_string(out.acceleration) + " out");
      expectWithinScaledLimits(Path(corner, 0.1, { {}, into, out }), v, Eigen::Vector2d::Constant(max_acceleration));
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, fasterLineOutOfABlendKeepsItsLimits)  // NOLINT
{
  // The faster motion out of the corner steps the factors up at the blend's middle only
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0.1, 0.2),
                                           Eigen::Vector2d(1.3, 0.7),
                                           Eigen::Vector2d(1.6, 1.9) };
  const Eigen::Vector2d v(1, 1);
  for (const double max_acceleration : { 1.0, 4.0 })
  {
    for (const LimitScale slow : { LimitScale{ 0.5, 0.5 }, LimitScale{ 1.0, 0.5 }, LimitScale{ 0.5, 1.0 } })
    {
      SCOPED_TRACE("acceleration " + std::to_string(max_acceleration) + ", factors " + std::to_string(slow.velocity) +
                   " " + std::to_string(slow.acceleration));
      const Eigen::Vector2d a = Eigen::Vector2d::Constant(max_acceleration);
      const Path path(corner, 0.1, { {}, slow, { 1.0, 1.0 } });
      const std::vector<double>& ends = path.getSegmentEnds();
      ASSERT_EQ(ends.size(), std::size_t{ 3 });
      EXPECT_FALSE(path.isLimitStep(ends[0]));
      EXPECT_TRUE(path.isLimitStep(ends[1]));
      EXPECT_FALSE(path.isLimitStep(ends[2]));
      expectWithinScaledLimits(path, v, a);
    }
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, accelerationStepBeforeABlendKeepsItsLimits)  // NOLINT
{
  // Cruising at the velocity limit, the forward pass lands on s = 1, where only the acceleration factor changes, and
  // goes on past it to the blend
  const std::list<Eigen::VectorXd> waypoints{
    Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(4, 0), Eigen::Vector2d(4, 1)
  };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  const Path path(waypoints, 0.1, { {}, { 1.0, 1.0 }, { 1.0, 0.5 }, { 1.0, 0.5 } });
  expectWithinScaledLimits(path, v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, limitStepTimeReadsTheSideWithTheLowerAccelerationFactor)  // NOLINT
{
  // The waypoint at s = 1 joins two collinear lines, so a step lies on it, at the time getTime gives. The acceleration
  // there has a value on each side, and the side with the lower acceleration factor holds the one within both sides'
  // limits
  const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(3, 0) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  struct Case
  {
    LimitScale into;
    LimitScale out;
    bool before{ false };
  };
  for (const Case& c : { Case{ { 0.3, 0.3 }, { 1.0, 1.0 }, true },     // slow into fast
                         Case{ { 1.0, 0.3 }, { 0.3, 1.0 }, true },     // braking into a lower velocity limit
                         Case{ { 1.0, 1.0 }, { 0.3, 0.3 }, false },    // fast into slow
                         Case{ { 0.3, 1.0 }, { 1.0, 1.0 }, false } })  // velocity only
  {
    SCOPED_TRACE("factors " + std::to_string(c.into.velocity) + " " + std::to_string(c.into.acceleration) + " into " +
                 std::to_string(c.out.velocity) + " " + std::to_string(c.out.acceleration));
    const Trajectory trajectory(Path(waypoints, 0.1, { {}, c.into, c.out }), v, a);
    ASSERT_TRUE(trajectory.isValid());
    const double time = trajectory.getTime(1.0);
    const PathData data = trajectory.getPathData(time);
    const PathData side = trajectory.getPathData(c.before ? time - 1e-9 : time + 1e-9);
    expectSameBits(data.path_acc, side.path_acc);
    expectSameBits(data.path_pos, c.before ? std::nextafter(1.0, 0.0) : 1.0);
    const double limit = std::min(c.into.acceleration, c.out.acceleration);
    EXPECT_LE(trajectory.getAcceleration(data).cwiseAbs().maxCoeff(), limit);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, brakingForTheEndCrossesAFasterStep)  // NOLINT
{
  const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1.05, 0) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  const Path path(waypoints, 0.1, { {}, { 0.25, 0.25 }, { 1.0, 1.0 } });
  expectWithinScaledLimits(path, v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, accelerationOnlyStepKeepsItsLimits)  // NOLINT
{
  const std::list<Eigen::VectorXd> collinear{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(2, 0) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  const Path path(collinear, 0.1, { {}, { 1.0, 1.0 }, { 1.0, 0.25 } });
  expectWithinScaledLimits(path, v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, closeLimitStepsStayWithinTheLimits)  // NOLINT
{
  // A step down and a step up 2e-6 apart, so that the first step's right-hand derivative is read on the second: only
  // a valid trajectory within the limits is expected
  const std::list<Eigen::VectorXd> waypoints{
    Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1.000002, 0), Eigen::Vector2d(2, 0)
  };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  const Path path(waypoints, 0.1, { {}, { 1.0, 1.0 }, { 0.5, 0.5 }, { 1.0, 1.0 } });
  expectWithinScaledLimits(path, v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, stepDownBetweenNearlyEqualLimitsKeepsItsLimits)  // NOLINT
{
  // The velocity factor steps down and the acceleration factor up at the blend's middle
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(22 * 0.3, 0),
                                           Eigen::Vector2d(23 * 0.3, 0.2),
                                           Eigen::Vector2d(24 * 0.3, 0) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  const Path path(corner, 0.05, { {}, { 0.6, 0.6 }, { 0.2, 0.9 } });
  expectWithinScaledLimits(path, v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, stepDownsAcrossManyMovesKeepTheirLimits)  // NOLINT
{
  // Factors that change at every waypoint, several of the steps down landing on the limit curve
  const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0),
                                              Eigen::Vector2d(0.20881919628574597, 0.10097625293170323),
                                              Eigen::Vector2d(-0.1651598617761354, 0.4376545306164209),
                                              Eigen::Vector2d(0.072069970706474251, 0.42287241637553935),
                                              Eigen::Vector2d(-0.22778139605963449, 0.57132464684529261),
                                              Eigen::Vector2d(-0.46736161500835405, 0.56460028779220617),
                                              Eigen::Vector2d(-0.40178449138659239, 0.37979501160803575) };
  const Eigen::Vector2d v(0.51162053811121289, 0.89249356083582543);
  const Eigen::Vector2d a(0.57244688679105571, 0.97993883057393716);
  const Path path(
      waypoints, 0.1, { { 0.5, 0.7 }, { 0.35, 1 }, { 0.35, 0.2 }, { 0.5, 1 }, { 1, 0.35 }, { 0.2, 1 }, { 1, 0.7 } });
  expectWithinScaledLimits(path, v, a);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, stepDownOntoAFallingVelocityCurveKeepsItsLimits)  // NOLINT
{
  // The velocity factor steps down at blends' middles, where the velocity limit curve of six joints can fall, for a
  // short stretch past the step, faster than braking can follow. Such a step is no switching point, and the next one
  // lies on that stretch's end
  struct Program
  {
    std::list<Eigen::VectorXd> waypoints;
    std::vector<LimitScale> scales;
    Eigen::VectorXd v;
    Eigen::VectorXd a;
  };
  const std::vector<Program> programs{ { { Eigen::VectorXd::Zero(6),
                                           (Eigen::VectorXd(6) << -0.33757324454940618,
                                            -0.26094127710116527,
                                            -0.15304120542244481,
                                            0.28176332344763838,
                                            -0.3476669989565524,
                                            0.37538472376433546)
                                               .finished(),
                                           (Eigen::VectorXd(6) << -0.38819381594351421,
                                            -0.16279692877738389,
                                            0.1941800219993679,
                                            0.28918345418607011,
                                            -0.39803990065027234,
                                            0.37895061481741055)
                                               .finished(),
                                           (Eigen::VectorXd(6) << -0.58401262813105304,
                                            -0.13970343111546343,
                                            0.22644285178418871,
                                            0.067866563596123919,
                                            -0.68090979478932945,
                                            0.49911498281293715)
                                               .finished() },
                                         { { 0.2, 0.5 }, { 0.5, 0.5 }, { 0.2, 0.5 }, { 0.5, 0.5 } },
                                         (Eigen::VectorXd(6) << 1.4348097431345339,
                                          1.4349709547453477,
                                          1.088647607209662,
                                          0.51953660854749861,
                                          0.52312242300804979,
                                          1.008634696621487)
                                             .finished(),
                                         (Eigen::VectorXd(6) << 0.75677494928570921,
                                          1.1557127387023591,
                                          0.63198370694590544,
                                          1.0979138994874078,
                                          1.458055752747597,
                                          1.1232130457665768)
                                             .finished() },
                                       { { Eigen::VectorXd::Zero(6),
                                           (Eigen::VectorXd(6) << 0.37592936489120982,
                                            0.32437017449849082,
                                            0.11512494838261428,
                                            0.15518220114554168,
                                            -0.039287311391842161,
                                            0.30012299620711408)
                                               .finished(),
                                           (Eigen::VectorXd(6) << 0.74739388851959632,
                                            0.036092840592851949,
                                            0.045687973251120895,
                                            -0.22896941734121631,
                                            -0.23980015627486764,
                                            0.0053739503387076892)
                                               .finished(),
                                           (Eigen::VectorXd(6) << 0.49393545788011584,
                                            0.40995972841436407,
                                            -0.019486562399296567,
                                            -0.40326136593794715,
                                            -0.42167709738541315,
                                            0.32068657352041957)
                                               .finished(),
                                           (Eigen::VectorXd(6) << 0.1069759315304098,
                                            0.42682786471460404,
                                            0.34959730581699999,
                                            -0.58378575243644804,
                                            -0.4087284646678952,
                                            0.61093113490382078)
                                               .finished() },
                                         { { 1.0, 0.5 }, { 0.7, 0.5 }, { 0.7, 0.5 }, { 0.2, 0.5 }, { 0.2, 0.5 } },
                                         (Eigen::VectorXd(6) << 1.3714183695118933,
                                          1.4545372355028872,
                                          1.2108093727135909,
                                          0.52827592501980492,
                                          0.51127556547764197,
                                          1.1663405901124468)
                                             .finished(),
                                         (Eigen::VectorXd(6) << 0.79693839943021982,
                                          0.61020547989350593,
                                          1.0852510247581932,
                                          0.51592160984227364,
                                          0.94990210790253427,
                                          1.4607235077095733)
                                             .finished() } };
  for (std::size_t i = 0; i < programs.size(); ++i)
  {
    SCOPED_TRACE("program " + std::to_string(i));
    const Program& program = programs[i];
    expectWithinScaledLimits(Path(program.waypoints, 0.1, program.scales), program.v, program.a);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, hitJustBeforeAStepUpStopsAtTheAccelerationCurve)  // NOLINT
{
  // At these time steps forward steps land on limit steps where the limit curve steps up. One that crosses the
  // acceleration curve before the step, a sink there, within the bisection's accuracy of the step must stop there,
  // though the velocity curve is the lower one after it
  struct Program
  {
    std::list<Eigen::VectorXd> waypoints;
    std::vector<LimitScale> scales;
    Eigen::Vector2d v;
    Eigen::Vector2d a;
    double time_step;
  };
  const std::vector<Program> programs{ { { Eigen::Vector2d(0, 0),
                                           Eigen::Vector2d(-0.10723645268324362, 0.31400419879913488),
                                           Eigen::Vector2d(-0.031663471024337614, 0.032099308963360829),
                                           Eigen::Vector2d(0.20698721368487519, -0.052461953615400597),
                                           Eigen::Vector2d(-0.12989586075709372, 0.27136707495115586) },
                                         { {}, { 0.35, 0.5 }, { 0.2, 0.5 }, { 0.2, 0.5 }, { 0.5, 0.5 } },
                                         Eigen::Vector2d(1.415013589636021, 0.89399958928268264),
                                         Eigen::Vector2d(0.79537138367707572, 0.53681354781484159),
                                         0.0017802234180476593 },
                                       { { Eigen::Vector2d(0, 0),
                                           Eigen::Vector2d(0.36634977066612084, -0.0073578471743406043),
                                           Eigen::Vector2d(0.16442702447765956, 0.20220262762064595),
                                           Eigen::Vector2d(0.276185245772191, 0.5166309015124193) },
                                         { {}, { 0.7, 0.5 }, { 0.2, 0.7 }, { 0.5, 0.7 } },
                                         Eigen::Vector2d(1.2261199784350469, 0.90583350480684111),
                                         Eigen::Vector2d(1.3438672860007213, 0.85682681850244768),
                                         0.00026447161535617618 } };
  for (std::size_t i = 0; i < programs.size(); ++i)
  {
    SCOPED_TRACE("program " + std::to_string(i));
    const Program& program = programs[i];
    expectWithinScaledLimits(Path(program.waypoints, 0.02, program.scales), program.v, program.a, program.time_step);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, backwardPassGoesOnFromWhereItCrossesTheLimitCurve)  // NOLINT
{
  // The first step of a backward pass from a switching point ends above the limit curve, which it crossed where the
  // curve is a sink. Above the curve no acceleration is feasible, so the pass must go on from the crossing, on or under
  // the curve, and not from the step's end. In the first program the switching point is a limit step at a blend's
  // middle, where a joint reverses; in the second a velocity switching point just after a blend's middle
  {
    SCOPED_TRACE("switching point on a limit step at a joint reversal");
    const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0),
                                                Eigen::Vector2d(-0.19706040988842985, 0.14122448703018736),
                                                Eigen::Vector2d(-0.3941208197768597, 0),
                                                Eigen::Vector2d(-0.59118122966528952, 0.14122448703018736),
                                                Eigen::Vector2d(-0.39412081977685964, 0.28244897406037472),
                                                Eigen::Vector2d(-0.59118122966528952, 0.42367346109056209) };
    const std::vector<LimitScale> scales{
      { 0.7, 1 }, { 0.5, 0.2 }, { 0.2, 0.5 }, { 1, 0.2 }, { 0.2, 1 }, { 0.7, 0.2 }
    };
    const Eigen::Vector2d v(0.6072196672968404, 0.78690486304798735);
    const Eigen::Vector2d a(1.2288444812945538, 0.84936926996521889);
    expectWithinScaledLimits(Path(waypoints, 0.02, scales), v, a, 0.0005);
  }
  {
    SCOPED_TRACE("velocity switching point after a blend's middle");
    Eigen::MatrixXd waypoints(7, 6);
    waypoints << 0, 0, 0, 0, 0, 0,  //
        -0.0072412552268139585, 0.39388689368888558, 0.00012030405918039833, 0.059778513093459655, 0.00227336637716995,
        0.16085138458871048,  //
        -0.11170681824373481, 0.23144859056747435, 0.03646034411276533, -0.044128053548772077, -0.16312374281325298,
        0.4358399373168601,  //
        -0.077681305908315901, 0.57819590491548667, -0.0077666271522189856, -0.20991891576064997, 0.22996697542453087,
        0.13328726733869645,  //
        0.23773522639616018, 0.71727526596002711, 0.12590917257426032, -0.33999657371127856, 0.082398513636596199,
        0.38619555406996403,  //
        0.26219894977195768, 0.51049422278987289, -0.054298750843306098, -0.66557927028460417, 0.1695275273623332,
        0.57068211303883531,  //
        -0.076959190050955029, 0.55694587948216145, -0.23958833865698881, -0.44237807263720874, 0.034069955875271618,
        0.92100303322546928;
    const std::vector<LimitScale> scales{ { 0.5, 0.7 }, { 0.5, 0.7 }, { 0.5, 0.5 }, { 0.5, 0.5 },
                                          { 0.5, 0.7 }, { 0.5, 0.7 }, { 0.5, 1 } };
    Eigen::VectorXd v(6);
    v << 0.50594426776009405, 1.2524682711204127, 0.78353026656832847, 1.1943837717567334, 1.4539991417348488,
        0.96448449444199835;
    Eigen::VectorXd a(6);
    a << 0.70781725537342655, 1.3929189415964123, 0.86760372406803365, 0.91580737386747568, 0.51474343367679709,
        1.3091076542017905;
    expectWithinScaledLimits(Path(asWaypoints(waypoints), 0.1, scales), v, a);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, forwardPassLeavesTheVelocityLimitCurveWhereItTurnsIntoASink)  // NOLINT
{
  // The forward pass follows the velocity limit curve into a step clipped onto a blend's end. Within that step the
  // binding joint changes and the curve turns down more steeply than the minimum acceleration at the step's start
  // allows, so the curve cannot be followed to the step's end: the pass must leave it there, not clamp onto it. Whether
  // a step spans the turn depends on the time step
  Eigen::MatrixXd waypoints(4, 6);
  waypoints << 0, 0, 0, 0, 0, 0,  //
      0.34724830074638507, 0.39635822956638461, 0.13918591257264143, -0.052630932271020919, 0.22658108999217108,
      0.36239418867272799,  //
      0.10306132116600514, 0.76284473460110913, 0.16730025612781807, -0.13504996382748932, 0.45363550521489893,
      0.39431715329325451,  //
      -0.29089337196474446, 0.89192007018080033, 0.54225927546852015, -0.14644027876978166, 0.51865454306074255,
      0.55792705986637525;
  const std::vector<LimitScale> scales{ { 0.2, 0.2 }, { 0.35, 0.35 }, { 0.2, 0.2 }, { 0.2, 0.2 } };
  Eigen::VectorXd v(6);
  v << 0.67774462587336237, 1.0179688342505089, 1.0989686115895325, 1.2630068611630454, 0.81063073960714593,
      0.75593692608927499;
  Eigen::VectorXd a(6);
  a << 1.4748178609391402, 1.0247674917689458, 0.61461463334444733, 1.0605848298013938, 0.90384388297633567,
      0.95249452903673926;
  expectWithinScaledLimits(Path(asWaypoints(waypoints), 0.1, scales), v, a, 0.001);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, integrationStepsKeepTheLimitsAtBothEnds)  // NOLINT
{
  // Each integration step takes a constant acceleration, the bound read at one of its ends. On a tight blend the bound
  // changes fast along the path, most of all where the pass gains room to accelerate, and must hold at the step's other
  // end too. The first program has no limit factors; in the second the forward pass gains room at a blend's middle,
  // where the acceleration factor steps up, and in the third the backward pass, where it steps down
  const std::list<Eigen::VectorXd> forward_waypoints{ Eigen::Vector2d(0, 0),
                                                      Eigen::Vector2d(0.054536884686292635, 0.0082979800052597422),
                                                      Eigen::Vector2d(-0.0039294932026787202, -0.00029396114713260355),
                                                      Eigen::Vector2d(-0.37714408020648182, -0.070662385579460585),
                                                      Eigen::Vector2d(-0.33569665020484907, 0.29871924241886449),
                                                      Eigen::Vector2d(-0.52057748223629452, 0.05867429843985178) };
  const Eigen::Vector2d forward_v(1.1793840710608527, 0.9571561440683416);
  const Eigen::Vector2d forward_a(1.4534836512938809, 1.1169831646476607);
  {
    SCOPED_TRACE("no limit factors");
    expectWithinScaledLimits(Path(forward_waypoints, 0.1), forward_v, forward_a);
  }
  {
    SCOPED_TRACE("forward pass after an acceleration step up");
    const std::vector<LimitScale> scales{
      { 0.7, 0.7 }, { 0.5, 0.5 }, { 0.7, 0.7 }, { 0.7, 0.7 }, { 1, 1 }, { 0.2, 0.2 }
    };
    expectWithinScaledLimits(Path(forward_waypoints, 0.02, scales), forward_v, forward_a, 0.0005);
  }
  {
    SCOPED_TRACE("backward pass before an acceleration step down");
    const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0),
                                                Eigen::Vector2d(0.36088654919456203, 0.25422230628902814),
                                                Eigen::Vector2d(0.39422027797183118, 0.11604246044052322),
                                                Eigen::Vector2d(0.3454627116427027, -0.053754144503167733),
                                                Eigen::Vector2d(0.36776207333207994, 0.021648706685897426),
                                                Eigen::Vector2d(0.061000766257349126, 0.0776385664125816),
                                                Eigen::Vector2d(0.19197210053193456, 0.021145766394448401),
                                                Eigen::Vector2d(0.4145846979152471, 0.20065141002418724) };
    const std::vector<LimitScale> scales{ { 0.35, 1 },   { 0.5, 0.5 },  { 1, 0.2 }, { 0.7, 1 },
                                          { 0.35, 0.5 }, { 0.5, 0.35 }, { 1, 0.7 }, { 0.2, 0.2 } };
    const Eigen::Vector2d v(1.1554896196671534, 0.96955471202391541);
    const Eigen::Vector2d a(0.96692217234479605, 0.87902219544255678);
    expectWithinScaledLimits(Path(waypoints, 0.1, scales), v, a);
  }
  {
    // A forward step ends on a segment end inside a blend where a joint reverses, so the feasible range after it is
    // that before it mirrored: the step's end must be read on the step's own segment
    SCOPED_TRACE("forward step ending where a joint reverses");
    const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0),
                                                Eigen::Vector2d(-0.22966103095733859, 0.18534744461415045),
                                                Eigen::Vector2d(-0.45932206191467717, 1.0187053978150118e-10),
                                                Eigen::Vector2d(-0.22966579354693603, -0.18534744441040937),
                                                Eigen::Vector2d(-0.45932206193010711, -0.37069488892268931),
                                                Eigen::Vector2d(-0.22966579334831558, -0.55604233343496923),
                                                Eigen::Vector2d(-0.45932206186258839, -0.74138977794724914),
                                                Eigen::Vector2d(-0.68897833037686118, -0.5560423335637309) };
    const std::vector<LimitScale> scales{ { 1, 0.7 },   { 0.35, 0.7 }, { 0.7, 1 },   { 0.5, 1 },
                                          { 0.2, 0.5 }, { 0.5, 0.2 },  { 0.2, 0.2 }, { 0.35, 0.35 } };
    const Eigen::Vector2d v(1.4782444067209002, 0.95502572900821148);
    const Eigen::Vector2d a(1.2745878962320583, 0.68426743268442847);
    expectWithinScaledLimits(Path(waypoints, 0.1, scales), v, a);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, passesFromASwitchingPointAtABlendJoinKeepTheLimits)  // NOLINT
{
  // Joints that reverse on short segments give tight blends, inside which the acceleration limit curve rises steeply
  // from the join with a line. Read inside the blend, the switching velocity at such a join lies above the curve at the
  // join, where no acceleration is feasible. The passes leave the join from a velocity at which their first steps keep
  // the limits at both ends. In the first program a forward pass leaves such a join; in the second a forward pass does
  // without limit factors, a backward pass with them
  const std::list<Eigen::VectorXd> first_waypoints{ Eigen::Vector2d(0, 0),
                                                    Eigen::Vector2d(-0.00063012443646712777, 0.055493936068447353),
                                                    Eigen::Vector2d(-0.0012602488729342555, 7.20843804757898e-07),
                                                    Eigen::Vector2d(-0.0018903733094013833, 0.055493935968662346),
                                                    Eigen::Vector2d(-0.0025204977458685111, 1.5588550672518409e-07),
                                                    Eigen::Vector2d(-0.0031506221823356388, 0.05549393613362763) };
  const std::vector<LimitScale> first_scales{ { 0.7, 0.7 }, { 0.5, 0.35 }, { 0.35, 0.2 },
                                              { 0.7, 1 },   { 1, 0.5 },    { 0.2, 0.7 } };
  const Eigen::Vector2d first_v(1.2967724235701015, 1.2712072711977869);
  const Eigen::Vector2d first_a(1.1803570906070791, 0.62428330505316143);
  {
    SCOPED_TRACE("first program, no limit factors");
    expectWithinScaledLimits(Path(first_waypoints, 0.1), first_v, first_a);
  }
  {
    SCOPED_TRACE("first program, limit factors");
    expectWithinScaledLimits(Path(first_waypoints, 0.1, first_scales), first_v, first_a);
  }
  {
    SCOPED_TRACE("first program, limit factors, tighter blends");
    expectWithinScaledLimits(Path(first_waypoints, 0.02, first_scales), first_v, first_a, 0.0005);
  }
  const std::list<Eigen::VectorXd> second_waypoints{ Eigen::Vector2d(0, 0),
                                                     Eigen::Vector2d(0.005033832700985741, -0.39048713622323739),
                                                     Eigen::Vector2d(0.010067665401971482, -2.1321317161815401e-07),
                                                     Eigen::Vector2d(0.0050338394303735042, 0.39048670979689415) };
  const Eigen::Vector2d second_v(0.81728202757902557, 0.52759150477700156);
  const Eigen::Vector2d second_a(1.2998528850819544, 0.73728591310580938);
  {
    SCOPED_TRACE("second program, no limit factors");
    expectWithinScaledLimits(Path(second_waypoints, 0.1), second_v, second_a);
  }
  {
    SCOPED_TRACE("second program, limit factors, tighter blends");
    const std::vector<LimitScale> scales{ { 0.35, 0.7 }, { 0.5, 0.35 }, { 0.5, 1 }, { 0.5, 0.2 } };
    expectWithinScaledLimits(Path(second_waypoints, 0.02, scales), second_v, second_a, 0.0005);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, firstStepsFromASwitchingPointAtAJoinKeepTheLimits)  // NOLINT
{
  // Random programs whose passes leave a switching point on a discontinuity of the limit curve, where on the curve the
  // bounds admit a single acceleration that the bounds at the end of a first step exclude. The passes leave from a
  // velocity at which their first steps keep the limits at both ends, so that no step overshoots them by more than the
  // integration's error inside it. The first two programs have no limit factors; in the third a joint's tangent
  // vanishes at a point that rounds onto a limit step
  struct Program
  {
    std::list<Eigen::VectorXd> waypoints;
    std::vector<LimitScale> scales;
    double max_deviation;
    Eigen::Vector2d v;
    Eigen::Vector2d a;
    double time_step;
  };
  const std::vector<Program> programs{ { { Eigen::Vector2d(0, 0),
                                           Eigen::Vector2d(-0.1350263459677091, 0.021934115809938693),
                                           Eigen::Vector2d(-0.014865536253005546, 0.0012079329289188742),
                                           Eigen::Vector2d(0.068460903794372294, 0.024347682895292433),
                                           Eigen::Vector2d(-0.16159058008005278, 0.18849720755545035),
                                           Eigen::Vector2d(-0.45028535129316988, 0.44722803788631416),
                                           Eigen::Vector2d(-0.69846970417943743, 0.21099641546652068) },
                                         {},
                                         0.1,
                                         Eigen::Vector2d(1.2593966334151043, 0.50222103029903087),
                                         Eigen::Vector2d(0.65395381533298047, 0.99831435337170671),
                                         0.001 },
                                       { { Eigen::Vector2d(0, 0),
                                           Eigen::Vector2d(-0.26905032729479289, -0.015345092619097001),
                                           Eigen::Vector2d(-0.25008126623386362, -0.20812084115569318),
                                           Eigen::Vector2d(-0.26746307746859582, -0.20740635229091725),
                                           Eigen::Vector2d(0.027851605804111057, -0.23537211149006401) },
                                         {},
                                         0.1,
                                         Eigen::Vector2d(1.145718058723687, 0.88968376626927337),
                                         Eigen::Vector2d(0.92046154367528765, 1.3540198667490979),
                                         0.001 },
                                       { { Eigen::Vector2d(0, 0),
                                           Eigen::Vector2d(-0.29205683872496202, 0.0010251772250656544),
                                           Eigen::Vector2d(-5.3349713535766341e-11, 0.0020503544501313089) },
                                         { { 0.69999999999999996, 0.20000000000000001 },
                                           { 0.34999999999999998, 1 },
                                           { 0.20000000000000001, 0.34999999999999998 } },
                                         0.02,
                                         Eigen::Vector2d(0.90648996452430497, 1.3798407668396004),
                                         Eigen::Vector2d(1.2144923479403098, 0.50291515751924432),
                                         0.0005 } };
  for (std::size_t i = 0; i < programs.size(); ++i)
  {
    SCOPED_TRACE("program " + std::to_string(i));
    const Program& program = programs[i];
    const Path path(program.waypoints, program.max_deviation, program.scales);
    const Trajectory trajectory(path, program.v, program.a, program.time_step);
    ASSERT_TRUE(trajectory.isValid());
    EXPECT_LT(worstAccelerationInSteps(path, trajectory, program.a, program.time_step), 1.01);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, integrationStepsWhoseEndsShareNoAccelerationKeepTheLimits)  // NOLINT
{
  // Random programs without limit factors in which a full integration step ends where the bounds admit accelerations,
  // but none that the bounds at its start admit too, so no constant acceleration keeps the limits at both of its ends
  // (Pham and Pham 2018, (22)). Such a step is halved until its ends share one, so that no step overshoots the limits
  // by more than the integration's error inside it
  std::vector<Program> programs(2);
  programs[0].waypoints.resize(4, 2);
  programs[0].waypoints << 0, 0, 0.16440484032476166, -0.071362769662576084, -0.13051509551950413, 0.051393665117696372,
      0.18104008227685031, 0.11504686397409915;
  programs[0].max_velocity = Eigen::Vector2d(1.0399743732301807, 1.4525149046913437);
  programs[0].max_acceleration = Eigen::Vector2d(0.69633022335893779, 1.3971354254820061);
  programs[1].waypoints.resize(7, 2);
  programs[1].waypoints << 0, 0, -0.1449248493953971, 0.064156167184252502, 0.24674733071092395, -0.21686343774653749,
      -0.079672187469311179, 0.020901135252946346, -0.35783034954764326, 0.19665583384436064, -0.39755642998129648,
      0.39951412034509592, -0.14310201134778117, 0.61907448719109337;
  programs[1].max_velocity = Eigen::Vector2d(0.53553938954852387, 0.80770473082770811);
  programs[1].max_acceleration = Eigen::Vector2d(1.2077383573160803, 0.60712579122486776);
  expectValidWithinAccelerationLimits(programs);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, passesFromAZeroTangentSwitchingPointKeepTheLimits)  // NOLINT
{
  // A random program with limit factors and tight blends whose passes leave switching points where a joint's tangent
  // vanishes (Kunz and Stilman 2012, (39)). On the limit curve the bounds are not continuous there, admitting an
  // interval of accelerations at the point and a single one next to it (Section VII-A.2), so a shorter step does not
  // bring its ends' bounds together: the first step of each pass from such a point is not halved, even where its ends
  // share no acceleration
  const std::list<Eigen::VectorXd> waypoints{ Eigen::Vector2d(0, 0),
                                              Eigen::Vector2d(0.15051397487126383, 0.15929000869710139),
                                              Eigen::Vector2d(2.2173429758964858e-11, 0.31858001739420277),
                                              Eigen::Vector2d(0.15051398081993433, 0.47787002609130413),
                                              Eigen::Vector2d(6.9583856787680531e-07, 0.63716003478840555) };
  const std::vector<LimitScale> scales{ { 0.34999999999999998, 1 },
                                        { 1, 0.5 },
                                        { 1, 0.34999999999999998 },
                                        { 0.69999999999999996, 1 },
                                        { 0.34999999999999998, 0.20000000000000001 } };
  const Eigen::Vector2d v(1.4484682511651386, 0.83111788942120635);
  const Eigen::Vector2d a(0.62984134215967247, 0.62484731691909379);
  const Path path(waypoints, 0.02, scales);
  const Trajectory trajectory(path, v, a, 0.0005);
  ASSERT_TRUE(trajectory.isValid());
  EXPECT_LT(worstAccelerationInSteps(path, trajectory, a, 0.0005), 1.01);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, tightBlendOvershootFallsWithTheSquareOfTheTimeStep)  // NOLINT
{
  // A step whose constant acceleration keeps the limits at both of its ends overshoots them inside it by an error of
  // the order of the square of its length (Pham and Pham 2018, App. D), so on a tight blend, where the overshoot lies
  // inside the steps, it falls fourfold with each halving of the time step
  const std::list<Eigen::VectorXd> corner{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(1, 1) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  const LimitScale full{ 1.0, 1.0 };
  const Path path(corner, 5e-5, { {}, full, full });
  // The probe interval of a 1 ms step is far shorter than each of these steps, so it reads every one of them
  std::vector<double> excesses;
  for (const double time_step : { 1e-3, 5e-4, 2.5e-4, 1.25e-4 })
  {
    const Trajectory trajectory(path, v, a, time_step);
    ASSERT_TRUE(trajectory.isValid());
    excesses.push_back(worstAccelerationInSteps(path, trajectory, a, 0.001) - 1.0);
  }
  for (std::size_t i = 0; i + 1 < excesses.size(); ++i)
  {
    SCOPED_TRACE("halving " + std::to_string(i));
    EXPECT_NEAR(excesses[i] / excesses[i + 1], 4.0, 0.2);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, randomlyScaledProgramsKeepTheirLimits)  // NOLINT
{
  // Random programs of 2 and 6 joints whose velocity and acceleration factors change independently at every waypoint
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> unit(-1.0, 1.0);
  const std::vector<double> factors{ 0.2, 0.35, 0.5, 0.7, 1.0 };
  std::uniform_int_distribution<std::size_t> pick(0, factors.size() - 1);
  std::uniform_int_distribution<int> waypoint_count(3, 8);
  for (int trial = 0; trial < 30; ++trial)
  {
    const Eigen::Index dof = (trial % 2 == 0) ? 2 : 6;
    std::list<Eigen::VectorXd> waypoints;
    std::vector<LimitScale> scales;
    Eigen::VectorXd position = Eigen::VectorXd::Zero(dof);
    const int count = waypoint_count(rng);
    for (int i = 0; i < count; ++i)
    {
      waypoints.push_back(position);
      scales.push_back({ factors[pick(rng)], factors[pick(rng)] });
      position += 0.4 * Eigen::VectorXd::NullaryExpr(dof, [&] { return unit(rng); });
    }
    const Eigen::VectorXd v = Eigen::VectorXd::NullaryExpr(dof, [&] { return 1.0 + (0.5 * unit(rng)); });
    const Eigen::VectorXd a = Eigen::VectorXd::NullaryExpr(dof, [&] { return 1.0 + (0.5 * unit(rng)); });

    SCOPED_TRACE("trial " + std::to_string(trial));
    expectWithinScaledLimits(Path(waypoints, 0.1, scales), v, a);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, coreEndVelocityUsesTheLastSegmentsLimit)  // NOLINT
{
  const std::list<Eigen::VectorXd> collinear{ Eigen::Vector2d(0, 0), Eigen::Vector2d(1, 0), Eigen::Vector2d(2, 0) };
  const Eigen::Vector2d v(1, 1);
  const Eigen::Vector2d a(1, 1);
  const Path path(collinear, 0.1, { {}, { 1.0, 1.0 }, { 0.5, 0.5 } });
  EXPECT_FALSE(Trajectory(path, v, a, 0.001, 0.0, 0.8).isValid());
  const Trajectory moving(path, v, a, 0.001, 0.0, 0.5);
  ASSERT_TRUE(moving.isValid());
  EXPECT_NEAR(moving.getPathData(moving.getDuration()).path_vel, 0.5, 1e-12);
}

namespace
{
using MoveProfiles = std::map<std::string, TimeOptimalTrajectoryGenerationMoveProfile::ConstPtr>;

/** @brief A move profile at half the velocity and acceleration limits, registered as SLOW */
MoveProfiles slowMoveProfiles()
{
  return { { "SLOW", std::make_shared<TimeOptimalTrajectoryGenerationMoveProfile>(0.5, 0.5) } };
}

/** @brief A move profile at the full velocity and acceleration limits, registered as FULL */
MoveProfiles fullMoveProfiles()
{
  return { { "FULL", std::make_shared<TimeOptimalTrajectoryGenerationMoveProfile>(1.0, 1.0) } };
}

/** @brief The override profile with both composite factors at 0.5 */
TimeOptimalTrajectoryGenerationCompositeProfile::Ptr createHalfSpeedProfile()
{
  auto profile = createOverrideProfile();
  profile->max_velocity_scaling_factor = 0.5;
  profile->max_acceleration_scaling_factor = 0.5;
  return profile;
}

/** @brief Give every move of a program without nested composites the profile name */
void setEveryMoveProfile(CompositeInstruction& program, const std::string& profile)
{
  for (auto& instruction : program)
    instruction.as<MoveInstructionPoly>().setProfile(profile);
}

/** @brief Expect the same moves, with the same bits in every position, time, velocity and acceleration */
void expectSameTiming(const CompositeInstruction& actual, const CompositeInstruction& expected)
{
  const std::size_t size = actual.flatten(moveFilter).size();
  ASSERT_EQ(size, expected.flatten(moveFilter).size());
  for (std::size_t i = 0; i < size; ++i)
  {
    SCOPED_TRACE("waypoint " + std::to_string(i));
    expectSameBits(waypointAt(actual, i).getPosition(), waypointAt(expected, i).getPosition());
    expectSameBits(waypointAt(actual, i).getTime(), waypointAt(expected, i).getTime());
    expectSameBits(waypointAt(actual, i).getVelocity(), waypointAt(expected, i).getVelocity());
    expectSameBits(waypointAt(actual, i).getAcceleration(), waypointAt(expected, i).getAcceleration());
  }
}
}  // namespace

bool TimeOptimalTrajectoryGenerationUnit::computeWithSlowMove(CompositeInstruction& program,
                                                              std::size_t slow_move) const
{
  program[slow_move].as<MoveInstructionPoly>().setProfile("SLOW");
  return computeWithOverrideProfile(program, nullptr, slowMoveProfiles());
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, moveProfilesSlowTheMotionIntoTheirWaypoint)  // NOLINT
{
  // 0 to 1 at v = a = 1, braking to 0.5 by waypoint 1, takes 1.625 s; 1 to 2 at v = a = 0.5 takes 2.5 s
  CompositeInstruction program = joint1Program({ 0, 1, 2 });
  ASSERT_TRUE(computeWithSlowMove(program, 2));
  EXPECT_NEAR(waypointAt(program, 2).getTime(), 4.125, 5e-3);
  EXPECT_NEAR(waypointAt(program, 1).getVelocity()[0], 0.5, 1e-3);
  EXPECT_LE(waypointAt(program, 1).getVelocity()[0], 0.5 * (1 + 1e-9));
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, unusedMoveProfilesChangeNothing)  // NOLINT
{
  CompositeInstruction with_unused = joint1Program({ 0, 1, 2 });
  CompositeInstruction without = joint1Program({ 0, 1, 2 });
  ASSERT_TRUE(computeWithOverrideProfile(
      with_unused,
      createOverrideProfile(),
      { { "UNUSED", std::make_shared<TimeOptimalTrajectoryGenerationMoveProfile>(0.5, 0.5) } }));
  ASSERT_TRUE(computeWithOverrideProfile(without));
  expectSameTiming(with_unused, without);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, moveProfilesReplaceTheCompositeScaling)  // NOLINT
{
  CompositeInstruction replaced = joint1Program({ 0, 1, 2 });
  setEveryMoveProfile(replaced, "FULL");
  ASSERT_TRUE(computeWithOverrideProfile(replaced, createHalfSpeedProfile(), fullMoveProfiles()));

  CompositeInstruction full = joint1Program({ 0, 1, 2 });
  ASSERT_TRUE(computeWithOverrideProfile(full));
  expectSameTiming(replaced, full);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, moveProfilesOnEveryMoveMatchTheComposite)  // NOLINT
{
  // Factors that are not powers of two round differently if multiplied in another order
  CompositeInstruction by_move = joint1Program({ 0, 1, 2 });
  setEveryMoveProfile(by_move, "SCALED");
  ASSERT_TRUE(computeWithOverrideProfile(
      by_move,
      createOverrideProfile(),
      { { "SCALED", std::make_shared<TimeOptimalTrajectoryGenerationMoveProfile>(0.3, 0.7) } }));

  auto scaled = createOverrideProfile();
  scaled->max_velocity_scaling_factor = 0.3;
  scaled->max_acceleration_scaling_factor = 0.7;
  CompositeInstruction by_composite = joint1Program({ 0, 1, 2 });
  ASSERT_TRUE(computeWithOverrideProfile(by_composite, scaled));
  expectSameTiming(by_move, by_composite);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, profileOverridesSelectTheMoveProfile)  // NOLINT
{
  CompositeInstruction overridden = joint1Program({ 0, 1, 2 });
  overridden[2].as<MoveInstructionPoly>().setProfileOverrides({ { name_, "SLOW" } });
  ASSERT_EQ(overridden[2].as<MoveInstructionPoly>().getProfile(), DEFAULT_PROFILE_KEY);
  ASSERT_TRUE(computeWithOverrideProfile(overridden, createOverrideProfile(), slowMoveProfiles()));

  CompositeInstruction named = joint1Program({ 0, 1, 2 });
  ASSERT_TRUE(computeWithSlowMove(named, 2));
  EXPECT_NEAR(waypointAt(named, 2).getTime(), 4.125, 5e-3);
  expectSameTiming(overridden, named);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, waypointOnAnAccelerationStepTakesTheLowerFactorsSide)  // NOLINT
{
  // Waypoint 1 lies between the moves into waypoints 1 and 2, on a straight line, so its acceleration has a value on
  // each side: the one of the move with the lower acceleration factor, or of the move out of it at equal factors
  const auto waypoint_1_acceleration = [this](double velocity_factor, double acceleration_factor, std::size_t move) {
    CompositeInstruction program = joint1Program({ 0, 0.5, 2 });
    program[move].as<MoveInstructionPoly>().setProfile("SCALED");
    const MoveProfiles scaled{
      { "SCALED", std::make_shared<TimeOptimalTrajectoryGenerationMoveProfile>(velocity_factor, acceleration_factor) }
    };
    EXPECT_TRUE(computeWithOverrideProfile(program, createOverrideProfile(), scaled));
    return waypointAt(program, 1).getAcceleration()[0];
  };
  // Still speeding up at waypoint 1, at 0.5 before it and 1 after it; the step that ends on waypoint 1 is shortened
  // onto it, which moves its acceleration by rounding of the integration
  const double slow_into_fast = waypoint_1_acceleration(1.0, 0.5, 1);
  EXPECT_NEAR(slow_into_fast, 0.5, 1e-3);
  EXPECT_LE(slow_into_fast, 0.5);
  // Braking at 1 into the slow move, cruising at its velocity limit after waypoint 1
  EXPECT_NEAR(waypoint_1_acceleration(0.5, 0.5, 2), 0.0, 1e-3);
  // Only the velocity factor steps: cruising at 0.5 before waypoint 1, speeding up at 1 after it
  EXPECT_NEAR(waypoint_1_acceleration(0.5, 1.0, 1), 1.0, 1e-3);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, reversalTakesTheAccelerationOfTheSlowerMove)  // NOLINT
{
  // The motion is cut at the reversal at waypoint 1, so it stops there: braking at the limit of the move into it, then
  // starting at the limit of the move out of it, both towards negative joint 1. The waypoint takes the value of the
  // move with the lower acceleration factor
  for (const std::size_t slow_move : { std::size_t{ 1 }, std::size_t{ 2 } })
  {
    CompositeInstruction program = joint1Program({ 0, 1, 0.5 });
    ASSERT_TRUE(computeWithSlowMove(program, slow_move));
    EXPECT_NEAR(waypointAt(program, 1).getAcceleration()[0], -0.5, 1e-9) << slow_move;
  }

  // At equal factors the later piece's: turning back 3e-3 short of straight back, it starts with joint 2 moving too
  const double turn = 3e-3;
  CompositeInstruction full;
  full.push_back(joint1Move(0));
  full.push_back(joint1Move(1));
  full.push_back(joint1Move(1 - (0.5 * std::cos(turn)), 0.5 * std::sin(turn)));
  ASSERT_TRUE(computeWithOverrideProfile(full));
  EXPECT_NEAR(waypointAt(full, 1).getAcceleration()[0], -1.0, 1e-9);
  EXPECT_NEAR(waypointAt(full, 1).getAcceleration()[1], std::tan(turn), 1e-9);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, blendedWaypointTakesTheLimitsOfBothItsMoves)  // NOLINT
{
  for (const std::size_t slow_move : { std::size_t{ 1 }, std::size_t{ 2 } })
  {
    SCOPED_TRACE("slow move " + std::to_string(slow_move));
    CompositeInstruction program;
    program.push_back(joint1Move(0, 0));
    program.push_back(joint1Move(1, 0));
    program.push_back(joint1Move(1, 1));
    CompositeInstruction plain = program;
    ASSERT_TRUE(computeWithSlowMove(program, slow_move));
    ASSERT_TRUE(computeWithOverrideProfile(plain, nullptr));
    // Still at the blend's middle; within the slow move's limits (0.5) at the waypoint the two halves share. On a blend
    // the acceleration of the step ending there is chosen at the step's start, so it keeps the limit to the
    // integration's tolerance, as every step does
    EXPECT_LT((waypointAt(program, 1).getPosition() - waypointAt(plain, 1).getPosition()).norm(), 1e-12);
    EXPECT_LE(waypointAt(program, 1).getVelocity().cwiseAbs().maxCoeff(), 0.5 * (1 + 1e-9));
    EXPECT_LE(waypointAt(program, 1).getAcceleration().cwiseAbs().maxCoeff(), 0.5 * 1.05);
  }
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, mergedWaypointsTakeTheSlowestMove)  // NOLINT
{
  // Waypoint 2 repeats waypoint 1 and is dropped, so its motion becomes part of the motion into waypoint 3
  CompositeInstruction merged = joint1Program({ 0, 1, 1.0005, 2 });
  ASSERT_TRUE(computeWithSlowMove(merged, 2));

  CompositeInstruction direct = joint1Program({ 0, 1, 2 });
  ASSERT_TRUE(computeWithSlowMove(direct, 2));
  EXPECT_NEAR(waypointAt(direct, 2).getTime(), 4.125, 5e-3);
  expectSameTiming(merged, direct);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, goalTakesTheSlowestMoveItReplaces)  // NOLINT
{
  // The goal repeats waypoint 2 and replaces it, so waypoint 2's motion becomes part of the motion into the goal
  CompositeInstruction replaced = joint1Program({ 0, 1, 2, 2.0005 });
  ASSERT_TRUE(computeWithSlowMove(replaced, 2));

  CompositeInstruction direct = joint1Program({ 0, 1, 2.0005 });
  ASSERT_TRUE(computeWithSlowMove(direct, 2));
  EXPECT_NEAR(waypointAt(direct, 2).getTime(), 4.126, 5e-3);
  expectSameTiming(replaced, direct);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, droppedGoalSlowsTheMotionIntoTheLastWaypoint)  // NOLINT
{
  // I/O keeps the goal from replacing waypoint 1, so the goal is dropped and its motion becomes part of the motion into
  // waypoint 1; 0 to 1 at v = a = 0.5 takes 1 + 1 + 1 s
  CompositeInstruction blocked = joint1Program({ 0, 1 });
  blocked.push_back(SetDigitalInstruction("io", 0, true));
  blocked.push_back(joint1Move(1.0005));
  ASSERT_TRUE(computeWithSlowMove(blocked, blocked.size() - 1));
  ASSERT_EQ(blocked.flatten(moveFilter).size(), 2);

  CompositeInstruction direct = joint1Program({ 0, 1 });
  ASSERT_TRUE(computeWithSlowMove(direct, 1));
  EXPECT_NEAR(waypointAt(direct, 1).getTime(), 3.0, 5e-3);
  expectSameTiming(blocked, direct);
}

namespace
{
/** @brief joint1Program({ 0, 1, 2 }) with joint 1 moving at 0.8 at the given waypoint */
CompositeInstruction programMovingAt(std::size_t waypoint)
{
  CompositeInstruction program = joint1Program({ 0, 1, 2 });
  program[waypoint].as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().setVelocity(joints(0.8));
  return program;
}
}  // namespace

TEST_F(TimeOptimalTrajectoryGenerationUnit, startVelocityIsCheckedAgainstTheFirstMotionsFactors)  // NOLINT
{
  // The first motion's move profile is slower than the start velocity
  auto profile = createOverrideProfile();
  profile->use_start_velocity = true;
  CompositeInstruction slowed = programMovingAt(0);
  slowed[1].as<MoveInstructionPoly>().setProfile("SLOW");
  EXPECT_FALSE(computeWithOverrideProfile(slowed, profile, slowMoveProfiles()));
  CompositeInstruction full = programMovingAt(0);
  EXPECT_TRUE(computeWithOverrideProfile(full, profile, slowMoveProfiles()));

  // The first motion's move profile allows the start velocity, which the composite's factors and the last motion's
  // do not
  auto half = createHalfSpeedProfile();
  half->use_start_velocity = true;
  CompositeInstruction sped_up = programMovingAt(0);
  sped_up[1].as<MoveInstructionPoly>().setProfile("FULL");
  EXPECT_TRUE(computeWithOverrideProfile(sped_up, half, fullMoveProfiles()));
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, endVelocityIsCheckedAgainstTheLastMotionsFactors)  // NOLINT
{
  // The last motion's move profile is slower than the end velocity
  auto profile = createOverrideProfile();
  profile->use_end_velocity = true;
  CompositeInstruction slowed = programMovingAt(2);
  slowed[2].as<MoveInstructionPoly>().setProfile("SLOW");
  EXPECT_FALSE(computeWithOverrideProfile(slowed, profile, slowMoveProfiles()));
  CompositeInstruction full = programMovingAt(2);
  EXPECT_TRUE(computeWithOverrideProfile(full, profile, slowMoveProfiles()));

  // The last motion's move profile allows the end velocity, which the composite's factors and the first motion's do
  // not
  auto half = createHalfSpeedProfile();
  half->use_end_velocity = true;
  CompositeInstruction sped_up = programMovingAt(2);
  sped_up[2].as<MoveInstructionPoly>().setProfile("FULL");
  EXPECT_TRUE(computeWithOverrideProfile(sped_up, half, fullMoveProfiles()));
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, moveScalingSurvivesAStop)  // NOLINT
{
  // The motion stops where it turns back at waypoint 1; at v = a = 1 each leg takes 2 s, and at v = a = 0.5 the leg
  // back takes 1 + 1 + 1 s
  CompositeInstruction slowed = joint1Program({ 0, 1, 0 });
  ASSERT_TRUE(computeWithSlowMove(slowed, 2));
  EXPECT_NEAR(waypointAt(slowed, 1).getTime(), 2.0, 5e-3);
  EXPECT_NEAR(waypointAt(slowed, 2).getTime(), 5.0, 5e-3);

  CompositeInstruction full = joint1Program({ 0, 1, 0 });
  ASSERT_TRUE(computeWithOverrideProfile(full));
  EXPECT_NEAR(waypointAt(full, 2).getTime(), 4.0, 5e-3);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, upsampledWaypointsKeepTheirMovesScaling)  // NOLINT
{
  CompositeInstruction sparse = joint1Program({ 0, 1, 2 });
  ASSERT_TRUE(computeWithSlowMove(sparse, 2));
  const double slowed_from = waypointAt(sparse, 1).getTime();

  auto profile = createOverrideProfile();
  profile->upsample_dt = 0.05;
  CompositeInstruction dense = joint1Program({ 0, 1, 2 });
  dense[2].as<MoveInstructionPoly>().setProfile("SLOW");
  ASSERT_TRUE(computeWithOverrideProfile(dense, profile, slowMoveProfiles()));

  int slowed = 0;
  for (const auto& move : dense.flatten(moveFilter))
  {
    const auto& waypoint = move.get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    if (!(waypoint.getTime() > slowed_from))
      continue;
    ++slowed;
    EXPECT_LE(std::abs(waypoint.getVelocity()[0]), 0.5 * (1 + 1e-9)) << "at " << waypoint.getTime();
    EXPECT_LE(std::abs(waypoint.getAcceleration()[0]), 0.5 * (1 + 1e-3)) << "at " << waypoint.getTime();
  }
  EXPECT_GT(slowed, 1);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, stillProgramWithMoveProfilesIsUnchanged)  // NOLINT
{
  CompositeInstruction slowed = joint1Program({ 0, 0 });
  ASSERT_TRUE(computeWithSlowMove(slowed, 1));

  CompositeInstruction plain = joint1Program({ 0, 0 });
  ASSERT_TRUE(computeWithOverrideProfile(plain));
  expectSameTiming(slowed, plain);
}

TEST_F(TimeOptimalTrajectoryGenerationUnit, invalidMoveProfileFactorsAreRejected)  // NOLINT
{
  const auto message = [this](double velocity_factor, double acceleration_factor) -> std::string {
    CompositeInstruction program = joint1Program({ 0, 1, 2 });
    program[1].as<MoveInstructionPoly>().setProfile("BAD");
    const MoveProfiles bad{
      { "BAD", std::make_shared<TimeOptimalTrajectoryGenerationMoveProfile>(velocity_factor, acceleration_factor) }
    };
    try
    {
      computeWithOverrideProfile(program, createOverrideProfile(), bad);
    }
    catch (const std::runtime_error& e)
    {
      return e.what();
    }
    return {};
  };
  for (double factor : { 0.0, 1.5, std::numeric_limits<double>::quiet_NaN() })
  {
    EXPECT_EQ(message(factor, 1.0),
              "TimeOptimalTrajectoryGeneration, move profile velocity scale factor must be in (0, 1]!")
        << factor;
    EXPECT_EQ(message(1.0, factor),
              "TimeOptimalTrajectoryGeneration, move profile acceleration scale factor must be in (0, 1]!")
        << factor;
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
