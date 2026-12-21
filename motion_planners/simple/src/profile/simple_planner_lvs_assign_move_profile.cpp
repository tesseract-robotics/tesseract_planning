/**
 * @file simple_planner_lvs_assign_move_profile.cpp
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

#include <tesseract/motion_planners/simple/profile/simple_planner_lvs_assign_move_profile.h>
#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/environment/environment.h>
#include <tesseract/kinematics/kinematic_group.h>
#include <tesseract/motion_planners/simple/interpolation.h>
#include <tesseract/motion_planners/utils.h>
#include <tesseract/motion_planners/types.h>

#include <yaml-cpp/yaml.h>
#include <tesseract/common/profile_plugin_factory.h>
#include <tesseract/common/utils.h>

namespace tesseract::motion_planners
{
SimplePlannerLVSAssignMoveProfile::SimplePlannerLVSAssignMoveProfile(double state_longest_valid_segment_length,
                                                                     double translation_longest_valid_segment_length,
                                                                     double rotation_longest_valid_segment_length,
                                                                     int min_steps,
                                                                     int max_steps)
  : state_longest_valid_segment_length(state_longest_valid_segment_length)
  , translation_longest_valid_segment_length(translation_longest_valid_segment_length)
  , rotation_longest_valid_segment_length(rotation_longest_valid_segment_length)
  , min_steps(min_steps)
  , max_steps(max_steps)
{
}

SimplePlannerLVSAssignMoveProfile::SimplePlannerLVSAssignMoveProfile(
    const YAML::Node& config,
    const tesseract::common::ProfilePluginFactory& /*plugin_factory*/)
  : SimplePlannerLVSAssignMoveProfile()
{
  try
  {
    if (YAML::Node n = config["state_longest_valid_segment_length"])
      state_longest_valid_segment_length = n.as<double>();
    if (YAML::Node n = config["translation_longest_valid_segment_length"])
      translation_longest_valid_segment_length = n.as<double>();
    if (YAML::Node n = config["rotation_longest_valid_segment_length"])
      rotation_longest_valid_segment_length = n.as<double>();
    if (YAML::Node n = config["min_steps"])
      min_steps = n.as<int>();
    if (YAML::Node n = config["max_steps"])
      max_steps = n.as<int>();
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("SimplePlannerLVSAssignMoveProfile: Failed to parse yaml config! Details: " +
                             std::string(e.what()));
  }
}

std::vector<tesseract::command_language::MoveInstructionPoly>
SimplePlannerLVSAssignMoveProfile::generate(const tesseract::command_language::MoveInstructionPoly& prev_instruction,
                                            const tesseract::command_language::MoveInstructionPoly& /*prev_seed*/,
                                            const tesseract::command_language::MoveInstructionPoly& base_instruction,
                                            const tesseract::command_language::InstructionPoly& /*next_instruction*/,
                                            const std::shared_ptr<const tesseract::environment::Environment>& env,
                                            const tesseract::common::ManipulatorInfo& global_manip_info) const
{
  KinematicGroupInstructionInfo prev(prev_instruction, *env, global_manip_info);
  KinematicGroupInstructionInfo base(base_instruction, *env, global_manip_info);

  Eigen::VectorXd j1;
  Eigen::Isometry3d p1_world;
  if (!prev.has_cartesian_waypoint)
  {
    j1 = prev.extractJointPosition();
    p1_world = prev.calcCartesianPose(j1);
  }
  else
  {
    p1_world = prev.extractCartesianPose();
    const auto& prev_cwp = prev.instruction.getWaypoint().as<tesseract::command_language::CartesianWaypointPoly>();
    if (prev_cwp.hasSeed())
    {
      // Use joint position of cartesian base_instruction
      j1 = prev_cwp.getSeed().position;
    }
    else
    {
      if (base.has_cartesian_waypoint)
      {
        const auto& base_cwp = base.instruction.getWaypoint().as<tesseract::command_language::CartesianWaypointPoly>();
        if (base_cwp.hasSeed())
        {
          // Use joint position of cartesian base_instruction as seed
          j1 = getClosestJointSolution(prev, base_cwp.getSeed().position);
        }
        else
        {
          // Use current env_state as seed
          j1 = getClosestJointSolution(prev, env->getCurrentJointValues(prev.manip->getJointIds()));
        }
      }
      else
      {
        // Use base_instruction as seed
        j1 = getClosestJointSolution(prev, base.extractJointPosition());
      }
    }
    if (j1.size() != 0)
      tesseract::common::enforceLimits<double>(j1, prev.manip->getLimits().joint_limits);
  }

  Eigen::VectorXd j2;
  Eigen::Isometry3d p2_world;
  if (!base.has_cartesian_waypoint)
  {
    j2 = base.extractJointPosition();
    p2_world = base.calcCartesianPose(j2);
  }
  else
  {
    p2_world = base.extractCartesianPose();
    const auto& base_cwp = base.instruction.getWaypoint().as<tesseract::command_language::CartesianWaypointPoly>();
    if (base_cwp.hasSeed())
    {
      // Use joint position of cartesian base_instruction
      j2 = base_cwp.getSeed().position;
    }
    else
    {
      if (prev.has_cartesian_waypoint)
      {
        const auto& prev_cwp = prev.instruction.getWaypoint().as<tesseract::command_language::CartesianWaypointPoly>();
        if (prev_cwp.hasSeed())
        {
          // Use joint position of cartesian prev_instruction as seed
          j2 = getClosestJointSolution(base, prev_cwp.getSeed().position);
        }
        else
        {
          // Use current env_state as seed
          j2 = getClosestJointSolution(base, env->getCurrentJointValues(base.manip->getJointIds()));
        }
      }
      else
      {
        // Use prev_instruction as seed
        j2 = getClosestJointSolution(base, prev.extractJointPosition());
      }
    }
    if (j2.size() != 0)
      tesseract::common::enforceLimits<double>(j2, base.manip->getLimits().joint_limits);
  }

  // An unreachable waypoint has no IK solution: substitute the other end, else the current state
  if (j1.size() == 0 && j2.size() == 0)
  {
    j2 = env->getCurrentJointValues(base.manip->getJointIds());
    tesseract::common::enforceLimits<double>(j2, base.manip->getLimits().joint_limits);
  }
  if (j1.size() == 0)
    j1 = j2;
  else if (j2.size() == 0)
    j2 = j1;

  double trans_dist = (p2_world.translation() - p1_world.translation()).norm();
  double rot_dist = Eigen::Quaterniond(p1_world.linear()).angularDistance(Eigen::Quaterniond(p2_world.linear()));
  double joint_dist = (j2 - j1).norm();

  int trans_steps = int(trans_dist / translation_longest_valid_segment_length) + 1;
  int rot_steps = int(rot_dist / rotation_longest_valid_segment_length) + 1;
  int joint_steps = int(joint_dist / state_longest_valid_segment_length) + 1;

  int steps = std::max(trans_steps, rot_steps);
  steps = std::max(steps, joint_steps);
  steps = std::max(steps, min_steps);
  steps = std::min(steps, max_steps);

  Eigen::MatrixXd states;
  // Replicate base_instruction joint position
  states = j2.replicate(1, steps + 1);

  // Linearly interpolate in cartesian space if linear move
  if (base_instruction.isLinear())
  {
    tesseract::common::VectorIsometry3d poses = interpolate(p1_world, p2_world, steps);
    for (auto& pose : poses)
      pose = base.working_frame_transform.inverse() * pose;

    assert(poses.size() == states.cols());
    return getInterpolatedInstructions(poses, base.manip->getJointIds(), states, base.instruction);
  }

  return getInterpolatedInstructions(base.manip->getJointIds(), states, base.instruction);
}

bool SimplePlannerLVSAssignMoveProfile::operator==(const SimplePlannerLVSAssignMoveProfile& rhs) const
{
  static auto max_diff = static_cast<double>(std::numeric_limits<float>::epsilon());

  bool equal = true;
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      state_longest_valid_segment_length, rhs.state_longest_valid_segment_length, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      translation_longest_valid_segment_length, rhs.translation_longest_valid_segment_length, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      rotation_longest_valid_segment_length, rhs.rotation_longest_valid_segment_length, max_diff);
  equal &= (min_steps == rhs.min_steps);
  equal &= (max_steps == rhs.max_steps);
  return equal;
}

bool SimplePlannerLVSAssignMoveProfile::operator!=(const SimplePlannerLVSAssignMoveProfile& rhs) const
{
  return !operator==(rhs);
}

}  // namespace tesseract::motion_planners
