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

#include <tesseract/common/profile_dictionary.h>
#include <tesseract/motion_planners/types.h>
#include <tesseract/motion_planners/simple/simple_motion_planner.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/move_instruction.h>

using namespace tesseract::motion_planners;
using namespace tesseract::command_language;

/** @brief How far past a joint limit the invalid start or goal is placed [rad] */
constexpr double LIMIT_OVERSHOOT{ 0.1 };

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

    PlannerRequest request;
    request.instructions = program;
    request.env = env_;
    request.profiles = std::make_shared<tesseract::common::ProfileDictionary>();

    const SimpleMotionPlanner planner("SimpleMotionPlannerTask");
    return planner.solve(request);
  }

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

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
