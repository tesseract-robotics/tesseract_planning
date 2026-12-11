/**
 * @file simple_motion_planner_unit.cpp
 * @brief Unit tests for SimpleMotionPlanner::solve
 *
 * @author Jelle Feringa
 * @date December 9, 2026
 *
 * @copyright Copyright (c) 2026, Southwest Research Institute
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
#include "simple_planner_test_utils.hpp"

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <array>
#include <cmath>
#include <sstream>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/kinematic_limits.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/srdf/kinematics_information.h>
#include <tesseract/scene_graph/graph.h>
#include <tesseract/environment/commands/add_scene_graph_command.h>
#include <tesseract/environment/commands/add_kinematics_information_command.h>
#include <tesseract/motion_planners/types.h>
#include <tesseract/motion_planners/simple/simple_motion_planner.h>
#include <tesseract/motion_planners/simple/profile/simple_planner_profile.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/utils.h>
#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/move_instruction.h>

using namespace tesseract::motion_planners;
using namespace tesseract::command_language;

/** @brief How far past a joint limit the invalid start or goal is placed [rad] */
constexpr double LIMIT_OVERSHOOT{ 0.1 };

/** @brief Default max_diff of tesseract::common::satisfiesLimits, the tolerance the planner checks states with [rad] */
constexpr double SATISFIES_LIMITS_TOLERANCE{ 1e-6 };

/** @brief How far past a joint limit the defective test profile places its planned state [rad] */
constexpr double PLANNED_OVERSHOOT{ 1e-3 };

/** @brief Ten times the satisfiesLimits tolerance, a tenth of the 1e-4 residue this planner used to accept [rad] */
constexpr double JUST_PAST_LIMIT_TOLERANCE{ 10 * SATISFIES_LIMITS_TOLERANCE };

/**
 * @brief A defective move profile: it returns the base instruction with its first joint a fixed distance past the
 * upper limit, so the planner produces a state outside the limits from inputs inside them
 */
class OvershootingMoveProfile : public SimplePlannerMoveProfile
{
public:
  /** @param overshoot How far past the upper limit of the first joint the planned state is placed [rad] */
  explicit OvershootingMoveProfile(double overshoot) : overshoot_(overshoot) {}

  std::vector<MoveInstructionPoly> generate(const MoveInstructionPoly& /*prev_instruction*/,
                                            const MoveInstructionPoly& /*prev_seed*/,
                                            const MoveInstructionPoly& base_instruction,
                                            const InstructionPoly& /*next_instruction*/,
                                            const std::shared_ptr<const tesseract::environment::Environment>& env,
                                            const tesseract::common::ManipulatorInfo& global_manip_info) const override
  {
    const Eigen::MatrixX2d joint_limits = env->getJointGroup(global_manip_info.manipulator)->getLimits().joint_limits;
    MoveInstructionPoly planned = base_instruction;
    Eigen::VectorXd position = getJointPosition(planned.getWaypoint());
    position(0) = joint_limits(0, 1) + overshoot_;
    setJointPosition(planned.getWaypoint(), position);
    return { planned };
  }

private:
  double overshoot_;
};

/**
 * @brief A move profile that records the joint position of the previous instruction it is given and returns the base
 * instruction unchanged, to observe the states the planner interpolates from
 */
class RecordingMoveProfile : public SimplePlannerMoveProfile
{
public:
  /** @param recorded_prev Receives the joint position of prev_instruction on each call */
  explicit RecordingMoveProfile(std::shared_ptr<Eigen::VectorXd> recorded_prev)
    : recorded_prev_(std::move(recorded_prev))
  {
  }

  std::vector<MoveInstructionPoly>
  generate(const MoveInstructionPoly& prev_instruction,
           const MoveInstructionPoly& /*prev_seed*/,
           const MoveInstructionPoly& base_instruction,
           const InstructionPoly& /*next_instruction*/,
           const std::shared_ptr<const tesseract::environment::Environment>& /*env*/,
           const tesseract::common::ManipulatorInfo& /*global_manip_info*/) const override
  {
    *recorded_prev_ = getJointPosition(prev_instruction.getWaypoint());
    return { base_instruction };
  }

private:
  std::shared_ptr<Eigen::VectorXd> recorded_prev_;
};

class TesseractPlanningSimpleMotionPlannerUnit : public TesseractPlanningSimplePlannerUnit
{
protected:
  /** @brief A configuration with every joint at zero, inside the limits of the iiwa */
  Eigen::VectorXd inside() const { return Eigen::VectorXd::Zero(static_cast<Eigen::Index>(joint_ids_.size())); }

  /** @brief A configuration with the first joint LIMIT_OVERSHOOT past its upper limit */
  Eigen::VectorXd outside() const
  {
    const Eigen::MatrixX2d joint_limits = env_->getJointGroup(manip_info_.manipulator)->getLimits().joint_limits;
    Eigen::VectorXd position = inside();
    position(0) = joint_limits(0, 1) + LIMIT_OVERSHOOT;
    return position;
  }

  /** @brief Solve a freespace move from start to goal with the default simple planner profile */
  PlannerResponse solve(const WaypointPoly& start, const WaypointPoly& goal) const
  {
    CompositeInstruction program("TEST_PROFILE", manip_info_);
    program.push_back(MoveInstruction(start, MoveInstructionType::FREESPACE, "TEST_PROFILE", manip_info_));
    program.push_back(MoveInstruction(goal, MoveInstructionType::FREESPACE, "TEST_PROFILE", manip_info_));
    return solve(program);
  }

  /** @brief Solve a program with the default simple planner profile */
  PlannerResponse solve(const CompositeInstruction& program) const
  {
    return solve(program, std::make_shared<tesseract::common::ProfileDictionary>());
  }

  /** @brief Solve a program with the given profiles, registered under PLANNER_NAME */
  PlannerResponse solve(const CompositeInstruction& program,
                        std::shared_ptr<const tesseract::common::ProfileDictionary> profiles) const
  {
    PlannerRequest request;
    request.instructions = program;
    request.env = env_;
    request.profiles = std::move(profiles);

    const SimpleMotionPlanner planner(PLANNER_NAME);
    return planner.solve(request);
  }

  /** @brief Solve a freespace move between two inside configurations whose move profile is OvershootingMoveProfile */
  PlannerResponse solveWithOvershootingProfile(double overshoot) const
  {
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    profiles->addProfile(PLANNER_NAME, TEST_PROFILE, std::make_shared<OvershootingMoveProfile>(overshoot));

    CompositeInstruction program(TEST_PROFILE, manip_info_);
    program.push_back(MoveInstruction(JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) },
                                      MoveInstructionType::FREESPACE,
                                      TEST_PROFILE,
                                      manip_info_));
    program.push_back(MoveInstruction(JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) },
                                      MoveInstructionType::FREESPACE,
                                      TEST_PROFILE,
                                      manip_info_));
    return solve(program, profiles);
  }

  /** @brief The name of the planner, which is the namespace its profiles are registered under */
  static constexpr auto PLANNER_NAME{ "SimpleMotionPlannerTask" };

  /** @brief The profile name of every instruction in these tests */
  static constexpr auto TEST_PROFILE{ "TEST_PROFILE" };

  /** @brief The response must be a failure whose message names the out-of-limits joint and its limits */
  void expectOutsideLimitsFailure(const PlannerResponse& response) const
  {
    EXPECT_FALSE(response.successful);
    EXPECT_NE(response.message.find(joint_ids_.front().name()), std::string::npos) << response.message;
    EXPECT_NE(response.message.find("outside joint limits"), std::string::npos) << response.message;
  }
};

TEST_F(TesseractPlanningSimpleMotionPlannerUnit, JointStartInsideLimitsSucceeds)  // NOLINT
{
  const PlannerResponse response = solve(JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) },
                                         JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) });
  EXPECT_TRUE(response.successful) << response.message;
}

TEST_F(TesseractPlanningSimpleMotionPlannerUnit, JointStartOnLimitSucceeds)  // NOLINT
{
  const Eigen::MatrixX2d joint_limits = env_->getJointGroup(manip_info_.manipulator)->getLimits().joint_limits;
  Eigen::VectorXd on_limit = inside();
  on_limit(0) = joint_limits(0, 1);
  const PlannerResponse response = solve(JointWaypointPoly{ JointWaypoint(joint_ids_, on_limit) },
                                         JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) });
  EXPECT_TRUE(response.successful) << response.message;
}

TEST_F(TesseractPlanningSimpleMotionPlannerUnit, JointStartOutsideLimitsFails)  // NOLINT
{
  expectOutsideLimitsFailure(solve(JointWaypointPoly{ JointWaypoint(joint_ids_, outside()) },
                                   JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) }));
}

TEST_F(TesseractPlanningSimpleMotionPlannerUnit, JointGoalOutsideLimitsFails)  // NOLINT
{
  expectOutsideLimitsFailure(solve(JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) },
                                   JointWaypointPoly{ JointWaypoint(joint_ids_, outside()) }));
}

TEST_F(TesseractPlanningSimpleMotionPlannerUnit, StateStartOutsideLimitsFails)  // NOLINT
{
  expectOutsideLimitsFailure(solve(StateWaypointPoly{ StateWaypoint(joint_ids_, outside()) },
                                   JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) }));
}

TEST_F(TesseractPlanningSimpleMotionPlannerUnit, CartesianSeedOutsideLimitsFails)  // NOLINT
{
  const auto manip = env_->getJointGroup(manip_info_.manipulator);
  CartesianWaypoint goal{ manip->calcFwdKin(inside()).at(manip_info_.tcp_frame) };
  goal.setSeed(tesseract::common::JointState(joint_ids_, outside()));
  expectOutsideLimitsFailure(
      solve(JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) }, CartesianWaypointPoly{ goal }));
}

/**
 * The limits of a joint state are looked up by joint name, not by position: with the joint names in reverse order,
 * joint_a1 = 3.0 lies outside the limits of joint_a1 but inside those of joint_a7 at the same index, and the reverse
 * holds for joint_a7 = 3.0.
 */
TEST_F(TesseractPlanningSimpleMotionPlannerUnit, JointLimitsAreLookedUpByName)  // NOLINT
{
  /** @brief Inside the limits of joint_a7 ([-3.054, 3.054] rad), outside those of joint_a1 ([-2.967, 2.967] rad) */
  constexpr double BETWEEN_A1_AND_A7_LIMITS{ 3.0 };

  const Eigen::MatrixX2d joint_limits = env_->getJointGroup(manip_info_.manipulator)->getLimits().joint_limits;
  const auto last = static_cast<Eigen::Index>(joint_ids_.size()) - 1;
  ASSERT_GT(BETWEEN_A1_AND_A7_LIMITS, joint_limits(0, 1));
  ASSERT_LT(BETWEEN_A1_AND_A7_LIMITS, joint_limits(last, 1));

  std::vector<tesseract::common::JointId> reversed_ids(joint_ids_.rbegin(), joint_ids_.rend());
  Eigen::VectorXd reversed_position = inside();
  reversed_position(0) = BETWEEN_A1_AND_A7_LIMITS;     // joint_a7
  reversed_position(last) = BETWEEN_A1_AND_A7_LIMITS;  // joint_a1

  const PlannerResponse response = solve(JointWaypointPoly{ JointWaypoint(reversed_ids, reversed_position) },
                                         JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) });
  EXPECT_FALSE(response.successful);

  std::ostringstream expected;
  expected << joint_ids_.front().name() << " = " << BETWEEN_A1_AND_A7_LIMITS << " not in [" << joint_limits(0, 0)
           << ", " << joint_limits(0, 1) << "]";
  EXPECT_NE(response.message.find(expected.str()), std::string::npos) << response.message;
  EXPECT_EQ(response.message.find(joint_ids_.back().name()), std::string::npos) << response.message;
}

/**
 * A start within the satisfiesLimits tolerance (1e-6) of a limit is valid input, and the planner clamps it exactly onto
 * the limit.
 */
TEST_F(TesseractPlanningSimpleMotionPlannerUnit, JointStartWithinLimitToleranceIsClampedOntoLimit)  // NOLINT
{
  /** @brief Below the 1e-6 tolerance of satisfiesLimits [rad] */
  constexpr double WITHIN_LIMIT_TOLERANCE{ 5e-7 };

  const Eigen::MatrixX2d joint_limits = env_->getJointGroup(manip_info_.manipulator)->getLimits().joint_limits;
  Eigen::VectorXd start = inside();
  start(0) = joint_limits(0, 1) + WITHIN_LIMIT_TOLERANCE;

  const PlannerResponse response = solve(JointWaypointPoly{ JointWaypoint(joint_ids_, start) },
                                         JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) });
  ASSERT_TRUE(response.successful) << response.message;

  const auto results = response.results.flatten(&moveFilter);
  ASSERT_FALSE(results.empty());
  const auto& planned_start = results.front().get().as<MoveInstructionPoly>().getWaypoint();
  ASSERT_TRUE(planned_start.isStateWaypoint());
  EXPECT_EQ(planned_start.as<StateWaypointPoly>().getPosition()(0), joint_limits(0, 1));
}

/**
 * The outermost start that satisfiesLimits accepts is valid input: the planner clamps it onto the limit before
 * interpolating, so no planned state inherits its deviation. In floating point, limit + 1e-6 itself lies just past the
 * tolerance (2.9668 + 1e-6 - 2.9668 > 1e-6), so the start is stepped back one ulp at a time until it is accepted.
 */
TEST_F(TesseractPlanningSimpleMotionPlannerUnit, JointStartAtLimitToleranceIsClampedOntoLimit)  // NOLINT
{
  const Eigen::MatrixX2d joint_limits = env_->getJointGroup(manip_info_.manipulator)->getLimits().joint_limits;
  const double upper = joint_limits(0, 1);
  Eigen::VectorXd start = inside();
  start(0) = upper + SATISFIES_LIMITS_TOLERANCE;
  while (!tesseract::common::satisfiesLimits<double>(start, joint_limits))
    start(0) = std::nextafter(start(0), upper);
  ASSERT_GT(start(0), upper);

  const PlannerResponse response = solve(JointWaypointPoly{ JointWaypoint(joint_ids_, start) },
                                         JointWaypointPoly{ JointWaypoint(joint_ids_, start) });
  ASSERT_TRUE(response.successful) << response.message;

  for (const auto& instruction : response.results.flatten(&moveFilter))
  {
    const auto& planned = instruction.get().as<MoveInstructionPoly>().getWaypoint();
    ASSERT_TRUE(planned.isStateWaypoint());
    EXPECT_EQ(planned.as<StateWaypointPoly>().getPosition()(0), upper);
  }
}

/**
 * An accepted start within the satisfiesLimits tolerance of a limit is clamped onto the limit before planning: the move
 * profile is handed the clamped start, not the raw input, so no planned state inherits its deviation.
 */
TEST_F(TesseractPlanningSimpleMotionPlannerUnit, MoveProfileReceivesStartClampedOntoLimit)  // NOLINT
{
  /** @brief Below the 1e-6 tolerance of satisfiesLimits, so the start is valid input [rad] */
  constexpr double START_WITHIN_LIMIT_TOLERANCE{ 5e-7 };

  const Eigen::MatrixX2d joint_limits = env_->getJointGroup(manip_info_.manipulator)->getLimits().joint_limits;
  const double upper = joint_limits(0, 1);
  Eigen::VectorXd start = inside();
  start(0) = upper + START_WITHIN_LIMIT_TOLERANCE;

  auto recorded_prev = std::make_shared<Eigen::VectorXd>();
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(PLANNER_NAME, TEST_PROFILE, std::make_shared<RecordingMoveProfile>(recorded_prev));

  CompositeInstruction program(TEST_PROFILE, manip_info_);
  program.push_back(MoveInstruction(JointWaypointPoly{ JointWaypoint(joint_ids_, start) },
                                    MoveInstructionType::FREESPACE,
                                    TEST_PROFILE,
                                    manip_info_));
  program.push_back(MoveInstruction(JointWaypointPoly{ JointWaypoint(joint_ids_, inside()) },
                                    MoveInstructionType::FREESPACE,
                                    TEST_PROFILE,
                                    manip_info_));

  const PlannerResponse response = solve(program, profiles);
  ASSERT_TRUE(response.successful) << response.message;
  ASSERT_EQ(recorded_prev->size(), start.size());
  EXPECT_EQ((*recorded_prev)(0), upper);
}

/**
 * The inputs lie inside the limits, but a defective move profile places a planned state past one. The planner reports
 * that as a failed response naming the joint, not as success with a state outside the limits.
 */
TEST_F(TesseractPlanningSimpleMotionPlannerUnit, PlannedStateOutsideLimitsFails)  // NOLINT
{
  const PlannerResponse response = solveWithOvershootingProfile(PLANNED_OVERSHOOT);
  expectOutsideLimitsFailure(response);
  EXPECT_NE(response.message.find("Planned state"), std::string::npos) << response.message;
}

/**
 * Inputs are clamped onto the limits before planning, so planned states are checked with the same satisfiesLimits
 * tolerance as the inputs: a planned state just past that tolerance is not accepted as numerical residue.
 */
TEST_F(TesseractPlanningSimpleMotionPlannerUnit, PlannedStateJustPastLimitToleranceFails)  // NOLINT
{
  const PlannerResponse response = solveWithOvershootingProfile(JUST_PAST_LIMIT_TOLERANCE);
  expectOutsideLimitsFailure(response);
  EXPECT_NE(response.message.find("Planned state"), std::string::npos) << response.message;
}

/**
 * The move instructions name a manipulator group whose joints are not part of the program's group, so the planned
 * states cannot be checked against the program's joint limits. That is a planning failure, not an exception.
 */
TEST_F(TesseractPlanningSimpleMotionPlannerUnit, PlannedJointsOutsideProgramManipulatorFail)  // NOLINT
{
  // A second iiwa, prefixed, whose chain is the program's manipulator group
  env_->applyCommand(std::make_shared<tesseract::environment::AddSceneGraphCommand>(*env_->getSceneGraph(), "second_"));
  tesseract::srdf::KinematicsInformation kin_info;
  kin_info.addChainGroup(
      "second_manipulator",
      { { tesseract::common::LinkId("second_base_link"), tesseract::common::LinkId("second_tool0") } });
  env_->applyCommand(std::make_shared<tesseract::environment::AddKinematicsInformationCommand>(kin_info));

  tesseract::common::ManipulatorInfo program_info = manip_info_;
  program_info.manipulator = "second_manipulator";
  program_info.tcp_frame = "second_tool0";
  program_info.working_frame = "second_base_link";

  /** @brief Every joint of a target configuration at this value, inside the limits of the iiwa [rad] */
  constexpr std::array<double, 3> TARGET_JOINT_VALUES{ 0.1, 0.2, 0.3 };

  // Cartesian move instructions without seed, planned for the first iiwa
  const auto manip = env_->getJointGroup(manip_info_.manipulator);
  CompositeInstruction program("TEST_PROFILE", program_info);
  for (const double q : TARGET_JOINT_VALUES)
  {
    const CartesianWaypoint wp{
      manip->calcFwdKin(Eigen::VectorXd::Constant(static_cast<Eigen::Index>(joint_ids_.size()), q))
          .at(manip_info_.tcp_frame)
    };
    program.push_back(
        MoveInstruction(CartesianWaypointPoly{ wp }, MoveInstructionType::FREESPACE, "TEST_PROFILE", manip_info_));
  }

  PlannerResponse response;
  EXPECT_NO_THROW(response = solve(program));  // NOLINT
  EXPECT_FALSE(response.successful);
  EXPECT_NE(response.message.find("is not part of manipulator 'second_manipulator'"), std::string::npos)
      << response.message;
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
