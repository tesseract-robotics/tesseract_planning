/**
 * @file simple_planner_lvs_assign_no_ik_move_profile.h
 * @brief
 *
 * @author Roelof Oomen
 * @date May 29, 2024
 *
 * @copyright Copyright (c) 2024, ROS Industrial Consortium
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

#ifndef TESSERACT_MOTION_PLANNERS_SIMPLE_PLANNER_LVS_ASSIGN_NO_IK_MOVE_PROFILE_H
#define TESSERACT_MOTION_PLANNERS_SIMPLE_PLANNER_LVS_ASSIGN_NO_IK_MOVE_PROFILE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Geometry>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/simple/profile/simple_planner_profile.h>

namespace YAML
{
class Node;
}

namespace tesseract::motion_planners
{
class SimplePlannerLVSAssignNoIKMoveProfile : public SimplePlannerMoveProfile
{
public:
  using Ptr = std::shared_ptr<SimplePlannerLVSAssignNoIKMoveProfile>;
  using ConstPtr = std::shared_ptr<const SimplePlannerLVSAssignNoIKMoveProfile>;

  /**
   * @brief SimplePlannerLVSAssignNoIKMoveProfile
   * @param state_longest_valid_segment_length The maximum joint distance (norm of changes to all joint positions)
   *between successive steps
   * @param translation_longest_valid_segment_length The maximum translation distance between successive steps
   * @param rotation_longest_valid_segment_length The maximum rotational distance between successive steps
   * @param min_steps The minimum number of steps for the plan
   * @param max_steps The maximum number of steps for the plan
   */
  SimplePlannerLVSAssignNoIKMoveProfile(double state_longest_valid_segment_length = 5 * M_PI / 180,
                                        double translation_longest_valid_segment_length = 0.1,
                                        double rotation_longest_valid_segment_length = 5 * M_PI / 180,
                                        int min_steps = 1,
                                        int max_steps = std::numeric_limits<int>::max());

  SimplePlannerLVSAssignNoIKMoveProfile(const YAML::Node& config,
                                        const tesseract::common::ProfilePluginFactory& plugin_factory);

  std::vector<tesseract::command_language::MoveInstructionPoly>
  generate(const tesseract::command_language::MoveInstructionPoly& prev_instruction,
           const tesseract::command_language::MoveInstructionPoly& prev_seed,
           const tesseract::command_language::MoveInstructionPoly& base_instruction,
           const tesseract::command_language::InstructionPoly& next_instruction,
           const std::shared_ptr<const tesseract::environment::Environment>& env,
           const tesseract::common::ManipulatorInfo& global_manip_info) const override;

  /** @brief The maximum joint distance, the norm of changes to all joint positions between successive steps. */
  double state_longest_valid_segment_length;

  /** @brief The maximum translation distance between successive steps */
  double translation_longest_valid_segment_length;

  /** @brief The maximum rotational distance between successive steps */
  double rotation_longest_valid_segment_length;

  /** @brief The minimum number of steps for the plan */
  int min_steps;

  /** @brief The maximum number of steps for the plan */
  int max_steps;

  bool operator==(const SimplePlannerLVSAssignNoIKMoveProfile& rhs) const;
  bool operator!=(const SimplePlannerLVSAssignNoIKMoveProfile& rhs) const;
};

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_SIMPLE_PLANNER_LVS_ASSIGN_NO_IK_MOVE_PROFILE_H
