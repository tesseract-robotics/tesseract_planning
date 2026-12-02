/**
 * @copyright Copyright (c) 2025, Southwest Research Institute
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
#include <kdl/velocityprofile_trap.hpp>
#include <tesseract/common/logging.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <algorithm>
#include <array>
#include <cmath>

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/environment/environment.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/time_parameterization/kdl/cereal_serialization.h>
#include <tesseract/time_parameterization/kdl/constant_tcp_speed_parameterization.h>
#include <tesseract/time_parameterization/kdl/constant_tcp_speed_parameterization_profiles.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>

namespace tesseract::time_parameterization
{
double timeAtDistance(double s, double s_total, double max_vel, double max_acc);
}  // namespace tesseract::time_parameterization

using namespace tesseract::time_parameterization;
using namespace tesseract::command_language;

// Initialize one-joint, straight-line trajectory
CompositeInstruction createStraightTrajectory(double max = 2.0)
{
  const int num = 10;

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

bool checkForVelocityAndAcceleration(const CompositeInstruction& program)
{
  for (const auto& i : program)
  {
    const auto& swp = i.as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    if (swp.getVelocity().size() == 0 || swp.getAcceleration().size() == 0)
      return false;
  }

  return true;
}

class ConstantTCPSpeedParameterizationUnit : public ::testing::Test
{
protected:
  std::string name_{ "ConstantTCPSpeedParameterizationUnit" };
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
};

TEST_F(ConstantTCPSpeedParameterizationUnit, profileConstructor)  // NOLINT
{
  ConstantTCPSpeedParameterizationCompositeProfile profile(3, 5, 7, 9, 11, 13);
  EXPECT_NEAR(profile.max_translational_velocity, 3, 1e-6);
  EXPECT_NEAR(profile.max_rotational_velocity, 5, 1e-6);
  EXPECT_NEAR(profile.max_translational_acceleration, 7, 1e-6);
  EXPECT_NEAR(profile.max_rotational_acceleration, 9, 1e-6);
  EXPECT_NEAR(profile.max_velocity_scaling_factor, 11, 1e-6);
  EXPECT_NEAR(profile.max_acceleration_scaling_factor, 13, 1e-6);
}

TEST_F(ConstantTCPSpeedParameterizationUnit, ConstantTCPSpeedParameterizationTest)  // NOLINT
{
  CompositeInstruction program = createStraightTrajectory();
  program.setManipulatorInfo(manip_);

  {
    // Profile
    auto profile = std::make_shared<ConstantTCPSpeedParameterizationCompositeProfile>();
    profile->max_translational_velocity = 0.5;
    profile->max_rotational_velocity = 0.5;
    profile->max_translational_acceleration = 0.5;
    profile->max_rotational_acceleration = 0.5;
    profile->max_velocity_scaling_factor = 1.0;
    profile->max_acceleration_scaling_factor = 1.0;

    // Serialization
    tesseract::common::testSerializationDerivedClass<tesseract::common::Profile,
                                                     ConstantTCPSpeedParameterizationCompositeProfile>(profile,
                                                                                                       "ConstantTCPSpee"
                                                                                                       "d"
                                                                                                       "Parameterizatio"
                                                                                                       "n"
                                                                                                       "Test");

    // Profile Dictionary
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);

    // Solve
    ConstantTCPSpeedParameterization time_parameterization(name_);
    EXPECT_EQ(time_parameterization.getName(), name_);
    EXPECT_TRUE(time_parameterization.compute(program, *env_, profiles));
    EXPECT_TRUE(checkForVelocityAndAcceleration(program));
    ASSERT_LT(program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime(), 5.001);

    // Error
    std::string empty_name;
    EXPECT_ANY_THROW(ConstantTCPSpeedParameterization(std::move(empty_name)));  // NOLINT
  }

  {
    // Profile
    auto profile = std::make_shared<ConstantTCPSpeedParameterizationCompositeProfile>();
    profile->max_translational_velocity = 1.0;
    profile->max_rotational_velocity = 0.5;
    profile->max_translational_acceleration = 0.5;
    profile->max_rotational_acceleration = 0.5;
    profile->max_velocity_scaling_factor = 1.0;
    profile->max_acceleration_scaling_factor = 1.0;

    // Profile Dictionary
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);

    // Solve
    ConstantTCPSpeedParameterization time_parameterization(name_);
    EXPECT_TRUE(time_parameterization.compute(program, *env_, profiles));
    EXPECT_TRUE(checkForVelocityAndAcceleration(program));
    ASSERT_LT(program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime(), 4.001);
  }
}

TEST_F(ConstantTCPSpeedParameterizationUnit, ShortPathTriangularProfile)  // NOLINT
{
  // A 0.05 rad sweep of joint_1 moves the TCP a few centimeters, far less than the v^2 / a = 2.0 needed to reach max
  // velocity, so the profile is triangular
  CompositeInstruction program = createStraightTrajectory(0.05);
  program.setManipulatorInfo(manip_);

  auto profile = std::make_shared<ConstantTCPSpeedParameterizationCompositeProfile>();
  profile->max_translational_velocity = 1.0;
  profile->max_rotational_velocity = 0.5;
  profile->max_translational_acceleration = 0.5;
  profile->max_rotational_acceleration = 0.5;
  profile->max_velocity_scaling_factor = 1.0;
  profile->max_acceleration_scaling_factor = 1.0;

  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);

  ConstantTCPSpeedParameterization time_parameterization(name_);
  ASSERT_TRUE(time_parameterization.compute(program, *env_, profiles));
  ASSERT_TRUE(checkForVelocityAndAcceleration(program));

  std::vector<double> times;
  for (const auto& instr : program)
    times.push_back(instr.as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime());

  const auto& first_wp = program.front().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
  const auto& last_wp = program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();

  // Rest to rest
  EXPECT_NEAR(first_wp.getVelocity().norm(), 0.0, 1e-9);
  EXPECT_NEAR(last_wp.getVelocity().norm(), 0.0, 1e-9);
  EXPECT_GT(times.back(), 0.0);

  // The waypoints are evenly spaced along the path and the profile is symmetric, so t(s) + t(s_total - s) must equal
  // the duration. This only holds if the waypoint times follow the triangular profile that KDL samples velocities from.
  const std::size_t n = times.size() - 1;
  for (std::size_t k = 0; k <= n; ++k)
  {
    EXPECT_NEAR(times[k] + times[n - k], times.back(), 1e-6) << "k = " << k;
    if (k > 0)
    {
      EXPECT_GT(times[k], times[k - 1]) << "k = " << k;
    }
  }

  // The interior waypoints must be moving: the TCP does not stop until the end of the profile
  for (std::size_t k = 1; k < n; ++k)
  {
    const auto& wp = program.at(k).as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    EXPECT_GT(std::abs(wp.getVelocity()[0]), 1e-6) << "k = " << k;
  }
}

TEST_F(ConstantTCPSpeedParameterizationUnit, ZeroLengthPath)  // NOLINT
{
  std::vector<tesseract::common::JointId> joint_ids = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"
  };

  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, std::make_shared<ConstantTCPSpeedParameterizationCompositeProfile>());
  ConstantTCPSpeedParameterization time_parameterization(name_);

  // A single waypoint, and several waypoints at the same pose
  for (const int num : { 1, 3 })
  {
    SCOPED_TRACE(num);

    CompositeInstruction program;
    for (int i = 0; i < num; ++i)
    {
      StateWaypoint swp{ joint_ids, Eigen::VectorXd::Zero(6) };
      program.push_back(MoveInstruction(swp, MoveInstructionType::FREESPACE));
    }
    program.setManipulatorInfo(manip_);

    EXPECT_TRUE(time_parameterization.compute(program, *env_, profiles));
    ASSERT_TRUE(checkForVelocityAndAcceleration(program));
    for (const auto& instr : program)
    {
      const auto& swp = instr.as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
      EXPECT_TRUE(swp.getVelocity().isZero());
      EXPECT_TRUE(swp.getAcceleration().isZero());
      EXPECT_DOUBLE_EQ(swp.getTime(), 0.0);
    }
  }
}

TEST(TimeAtDistance, Trapezoidal)  // NOLINT
{
  // Long enough to reach max velocity: t_acc = 0.5, s_acc = 0.25, s_flat = 1.5, t_tot = 2.5
  const double v = 1.0;
  const double a = 2.0;
  const double s_total = 2.0;

  EXPECT_NEAR(timeAtDistance(0.0, s_total, v, a), 0.0, 1e-12);
  EXPECT_NEAR(timeAtDistance(0.125, s_total, v, a), std::sqrt(0.125), 1e-12);    // accelerating
  EXPECT_NEAR(timeAtDistance(0.25, s_total, v, a), 0.5, 1e-12);                  // end of acceleration
  EXPECT_NEAR(timeAtDistance(1.0, s_total, v, a), 1.25, 1e-12);                  // cruising
  EXPECT_NEAR(timeAtDistance(1.75, s_total, v, a), 2.0, 1e-12);                  // start of deceleration
  EXPECT_NEAR(timeAtDistance(1.9, s_total, v, a), 2.5 - std::sqrt(0.1), 1e-12);  // decelerating
  EXPECT_NEAR(timeAtDistance(2.0, s_total, v, a), 2.5, 1e-12);
}

TEST(TimeAtDistance, Triangular)  // NOLINT
{
  // Too short to reach max velocity (s_total < v^2 / a): v_peak = sqrt(0.5), s_acc = 0.25, t_tot = 2 * sqrt(0.5)
  const double v = 1.0;
  const double a = 1.0;
  const double s_total = 0.5;

  EXPECT_NEAR(timeAtDistance(0.125, s_total, v, a), 0.5, 1e-12);                         // accelerating
  EXPECT_NEAR(timeAtDistance(0.25, s_total, v, a), std::sqrt(0.5), 1e-12);               // peak velocity
  EXPECT_NEAR(timeAtDistance(0.375, s_total, v, a), 2.0 * std::sqrt(0.5) - 0.5, 1e-12);  // decelerating
  EXPECT_NEAR(timeAtDistance(0.5, s_total, v, a), 2.0 * std::sqrt(0.5), 1e-12);

  // Must not be the duration of an unclamped trapezoid: s_total / v + v / a
  EXPECT_GT(std::abs(timeAtDistance(s_total, s_total, v, a) - 1.5), 1e-3);
}

TEST(TimeAtDistance, BoundaryNoFlat)  // NOLINT
{
  // Exactly long enough to reach max velocity (s_total == v^2 / a), so there is no cruise segment
  const double v = 1.0;
  const double a = 1.0;
  const double s_total = 1.0;

  EXPECT_NEAR(timeAtDistance(0.25, s_total, v, a), std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(timeAtDistance(0.5, s_total, v, a), 1.0, 1e-12);
  EXPECT_NEAR(timeAtDistance(0.75, s_total, v, a), 2.0 - std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(timeAtDistance(1.0, s_total, v, a), 2.0, 1e-12);
}

TEST(TimeAtDistance, Clamping)  // NOLINT
{
  // Trapezoidal (t_tot = 2.5) and triangular (t_tot = 2 * sqrt(0.5)) profiles
  EXPECT_NEAR(timeAtDistance(-1.0, 2.0, 1.0, 2.0), 0.0, 1e-12);
  EXPECT_NEAR(timeAtDistance(3.0, 2.0, 1.0, 2.0), 2.5, 1e-12);
  EXPECT_NEAR(timeAtDistance(-1.0, 0.5, 1.0, 1.0), 0.0, 1e-12);
  EXPECT_NEAR(timeAtDistance(1.5, 0.5, 1.0, 1.0), 2.0 * std::sqrt(0.5), 1e-12);
}

TEST(TimeAtDistance, MatchesKDLProfile)  // NOLINT
{
  struct Params
  {
    const char* name;
    double v;
    double a;
    double s_total;
  };

  const std::array<Params, 3> cases{ {
      { "trapezoidal", 1.0, 2.0, 2.0 },
      { "triangular", 1.0, 1.0, 0.5 },
      { "no_flat", 1.0, 1.0, 1.0 },
  } };

  for (const auto& c : cases)
  {
    SCOPED_TRACE(c.name);

    KDL::VelocityProfile_Trap profile(c.v, c.a);
    profile.SetProfile(0.0, c.s_total);

    EXPECT_NEAR(timeAtDistance(c.s_total, c.s_total, c.v, c.a), profile.Duration(), 1e-9);

    // timeAtDistance must invert the profile that compute() samples with traj.Vel(t) / traj.Acc(t)
    const int n = 201;
    double prev_t = -1.0;
    for (int i = 0; i < n; ++i)
    {
      const double s = c.s_total * i / (n - 1);
      const double t = timeAtDistance(s, c.s_total, c.v, c.a);
      EXPECT_NEAR(profile.Pos(t), s, 1e-9) << "s = " << s;
      EXPECT_GE(t, prev_t) << "s = " << s;
      prev_t = t;
    }

    // Continuous across the acceleration -> cruise -> deceleration boundaries
    const double v_peak = std::min(c.v, std::sqrt(c.a * c.s_total));
    const double s_acc = 0.5 * v_peak * v_peak / c.a;
    const double eps = 1e-9;
    for (const double s_b : { s_acc, c.s_total - s_acc })
    {
      const double t_lo = timeAtDistance(s_b - eps, c.s_total, c.v, c.a);
      const double t_hi = timeAtDistance(s_b + eps, c.s_total, c.v, c.a);
      EXPECT_NEAR(t_lo, t_hi, 1e-6) << "boundary s = " << s_b;
    }
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  tesseract::common::getLogger()->set_level(spdlog::level::debug);
  return RUN_ALL_TESTS();
}
