/**
 * @file simple_planner_fixed_size_assign_move_profile.cpp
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

#include <tesseract/motion_planners/simple/profile/simple_planner_fixed_size_assign_move_profile.h>
#include <tesseract/motion_planners/simple/interpolation.h>
#include <tesseract/motion_planners/types.h>
#include <tesseract/motion_planners/utils.h>

#include <tesseract/common/joint_state.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/kinematic_limits.h>
#include <tesseract/environment/environment.h>
#include <tesseract/kinematics/kinematic_group.h>
#include <tesseract/command_language/poly/cartesian_waypoint_poly.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/waypoint_poly.h>

#include <yaml-cpp/yaml.h>
#include <tesseract/common/profile_plugin_factory.h>

namespace tesseract::motion_planners
{
SimplePlannerFixedSizeAssignMoveProfile::SimplePlannerFixedSizeAssignMoveProfile(int freespace_steps, int linear_steps)
  : freespace_steps(freespace_steps), linear_steps(linear_steps)
{
}

SimplePlannerFixedSizeAssignMoveProfile::SimplePlannerFixedSizeAssignMoveProfile(
    const YAML::Node& config,
    const tesseract::common::ProfilePluginFactory& /*plugin_factory*/)
  : SimplePlannerFixedSizeAssignMoveProfile()
{
  try
  {
    if (YAML::Node n = config["freespace_steps"])
      freespace_steps = n.as<int>();
    if (YAML::Node n = config["linear_steps"])
      linear_steps = n.as<int>();
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("SimplePlannerFixedSizeAssignMoveProfile: Failed to parse yaml config! Details: " +
                             std::string(e.what()));
  }
}

std::vector<tesseract::command_language::MoveInstructionPoly> SimplePlannerFixedSizeAssignMoveProfile::generate(
    const tesseract::command_language::MoveInstructionPoly& /*prev_instruction*/,
    const tesseract::command_language::MoveInstructionPoly& prev_seed,
    const tesseract::command_language::MoveInstructionPoly& base_instruction,
    const tesseract::command_language::InstructionPoly& /*next_instruction*/,
    const std::shared_ptr<const tesseract::environment::Environment>& env,
    const tesseract::common::ManipulatorInfo& global_manip_info) const
{
  KinematicGroupInstructionInfo prev(prev_seed, *env, global_manip_info);
  KinematicGroupInstructionInfo base(base_instruction, *env, global_manip_info);

  Eigen::VectorXd j2;
  if (!base.has_cartesian_waypoint)
  {
    j2 = base.extractJointPosition();
  }
  else
  {
    // Determine base_instruction joint position and replicate
    const auto& base_cwp = base.instruction.getWaypoint().as<tesseract::command_language::CartesianWaypointPoly>();
    if (base_cwp.hasSeed())
    {
      // Use joint position of cartesian base_instruction
      j2 = base_cwp.getSeed().position;
    }
    else
    {
      Eigen::VectorXd seed;
      bool prev_has_position = true;
      if (prev.has_cartesian_waypoint)
      {
        const auto& prev_cwp = prev.instruction.getWaypoint().as<tesseract::command_language::CartesianWaypointPoly>();
        if (prev_cwp.hasSeed())
        {
          // Use joint position of the previous cartesian waypoint as seed
          seed = prev_cwp.getSeed().position;
        }
        else
        {
          // Use current env_state as seed
          seed = env->getCurrentJointValues(base.manip->getJointIds());
          prev_has_position = false;
        }
      }
      else
      {
        // Use the previous waypoint as seed
        seed = prev.extractJointPosition();
      }
      j2 = getClosestJointSolution(base, seed);

      // An unreachable target has no IK solution: hold the previous waypoint, else the seed
      if (j2.size() == 0 && !prev_has_position)
        j2 = getClosestJointSolution(prev, seed);
      if (j2.size() == 0)
        j2 = seed;
    }
    tesseract::common::enforceLimits<double>(j2, base.manip->getLimits().joint_limits);
  }

  Eigen::MatrixXd states;
  // Replicate base_instruction joint position
  if (base.instruction.isLinear())
    states = j2.replicate(1, linear_steps + 1);
  else if (base.instruction.isFreespace())
    states = j2.replicate(1, freespace_steps + 1);
  else
    throw std::runtime_error("stateJointJointWaypointFixedSize: Unsupported MoveInstructionType!");

  // Linearly interpolate in cartesian space if linear move
  if (base_instruction.isLinear())
  {
    Eigen::Isometry3d p1_world;
    if (prev.has_cartesian_waypoint)
      p1_world = prev.extractCartesianPose();
    else
      p1_world = prev.calcCartesianPose(prev.extractJointPosition());

    Eigen::Isometry3d p2_world;
    if (base.has_cartesian_waypoint)
      p2_world = base.extractCartesianPose();
    else
      p2_world = base.calcCartesianPose(base.extractJointPosition());

    tesseract::common::VectorIsometry3d poses = interpolate(p1_world, p2_world, linear_steps);
    for (auto& pose : poses)
      pose = base.working_frame_transform.inverse() * pose;

    assert(poses.size() == states.cols());
    return getInterpolatedInstructions(poses, base.manip->getJointIds(), states, base.instruction);
  }

  return getInterpolatedInstructions(base.manip->getJointIds(), states, base.instruction);
}

bool SimplePlannerFixedSizeAssignMoveProfile::operator==(const SimplePlannerFixedSizeAssignMoveProfile& rhs) const
{
  bool equal = true;
  equal &= (freespace_steps == rhs.freespace_steps);
  equal &= (linear_steps == rhs.linear_steps);
  return equal;
}

bool SimplePlannerFixedSizeAssignMoveProfile::operator!=(const SimplePlannerFixedSizeAssignMoveProfile& rhs) const
{
  return !operator==(rhs);
}

}  // namespace tesseract::motion_planners
