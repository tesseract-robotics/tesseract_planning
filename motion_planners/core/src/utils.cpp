/**
 * @file utils.h
 * @brief Planner utility functions.
 *
 * @author Levi Armstrong
 * @date April 18, 2018
 *
 * @copyright Copyright (c) 2017, Southwest Research Institute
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
#include <Eigen/Geometry>
#include <algorithm>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <vector>
#include <cassert>
#include <tesseract/common/logging.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/joint_state.h>
#include <tesseract/common/types.h>

#include <tesseract/collision/types.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/collision/discrete_contact_manager.h>

#include <tesseract/scene_graph/scene_state.h>
#include <tesseract/state_solver/state_solver.h>

#include <tesseract/environment/environment.h>
#include <tesseract/environment/utils.h>

#include <tesseract/command_language/poly/waypoint_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/command_language/poly/joint_waypoint_poly.h>
#include <tesseract/command_language/poly/cartesian_waypoint_poly.h>

#include <tesseract/command_language/poly/instruction_poly.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>

#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/utils.h>

#include <tesseract/motion_planners/contact_check_program_errors.h>
#include <tesseract/motion_planners/utils.h>

namespace tesseract::motion_planners
{
Eigen::Isometry3d calcPose(const tesseract::command_language::WaypointPoly& wp,
                           const tesseract::common::LinkId& working_frame,
                           const tesseract::common::LinkId& tip_link,
                           const Eigen::Isometry3d& tcp,
                           const tesseract::scene_graph::SceneState& current_state,
                           tesseract::scene_graph::StateSolver& state_solver)
{
  if (wp.isStateWaypoint())
  {
    const auto& swp = wp.as<tesseract::command_language::StateWaypointPoly>();
    assert(static_cast<long>(swp.getJointIds().size()) == swp.getPosition().size());
    tesseract::scene_graph::SceneState state = state_solver.getState(swp.getJointIds(), swp.getPosition());
    return (state.link_transforms.at(tip_link) * tcp);
  }

  if (wp.isJointWaypoint())
  {
    const auto& jwp = wp.as<tesseract::command_language::JointWaypointPoly>();
    assert(static_cast<long>(jwp.getJointIds().size()) == jwp.getPosition().size());
    tesseract::scene_graph::SceneState state = state_solver.getState(jwp.getJointIds(), jwp.getPosition());
    return (state.link_transforms.at(tip_link) * tcp);
  }

  if (wp.isCartesianWaypoint())
  {
    const auto& cwp = wp.as<tesseract::command_language::CartesianWaypointPoly>();
    if (!working_frame.isValid())
      return cwp.getTransform();

    return (current_state.link_transforms.at(working_frame) * cwp.getTransform());
  }

  throw std::runtime_error("toToolpath: Unsupported Waypoint Type!");
}

tesseract::common::Toolpath toToolpath(const tesseract::command_language::InstructionPoly& instruction,
                                       const tesseract::environment::Environment& env)
{
  using namespace tesseract::motion_planners;
  if (instruction.isCompositeInstruction())
  {
    const auto& ci = instruction.as<tesseract::command_language::CompositeInstruction>();
    return toToolpath(ci, env);
  }

  if (instruction.isMoveInstruction())
  {
    const auto& mi = instruction.as<tesseract::command_language::MoveInstructionPoly>();
    return toToolpath(mi, env);
  }

  throw std::runtime_error("toToolpath: Unsupported Instruction Type!");
}

tesseract::common::VectorIsometry3d toPoses(const tesseract::command_language::CompositeInstruction& ci,
                                            const tesseract::common::ManipulatorInfo& parent_mi,
                                            const tesseract::environment::Environment& env,
                                            const tesseract::scene_graph::SceneState& state,
                                            tesseract::scene_graph::StateSolver& state_solver)
{
  tesseract::common::VectorIsometry3d poses;
  std::vector<std::reference_wrapper<const tesseract::command_language::InstructionPoly>> fi =
      ci.flatten(tesseract::command_language::moveFilter);
  for (const auto& i : fi)
  {
    tesseract::common::ManipulatorInfo manip_info;

    // Check for updated manipulator information and get waypoint
    tesseract::command_language::WaypointPoly wp;
    if (i.get().isMoveInstruction())
    {
      const auto& mi = i.get().as<tesseract::command_language::MoveInstructionPoly>();
      manip_info = parent_mi.getCombined(mi.getManipulatorInfo());
      wp = mi.getWaypoint();
    }
    else
    {
      throw std::runtime_error("toToolpath: Unsupported Instruction Type!");
    }

    // Extract TCP
    Eigen::Isometry3d tcp_offset = env.findTCPOffset(manip_info);

    // Calculate pose
    poses.push_back(calcPose(wp, manip_info.working_frame, manip_info.tcp_frame, tcp_offset, state, state_solver));
  }

  return poses;
}

tesseract::common::Toolpath toToolpath(const tesseract::command_language::CompositeInstruction& ci,
                                       const tesseract::environment::Environment& env)
{
  if (ci.empty())
    return {};

  tesseract::scene_graph::StateSolver::UPtr state_solver = env.getStateSolver();
  tesseract::scene_graph::SceneState state = env.getState();

  // Assume all the plan instructions have the same manipulator as the composite
  assert(!ci.getManipulatorInfo().empty());
  const tesseract::common::ManipulatorInfo& composite_mi = ci.getManipulatorInfo();

  if (ci.front().isCompositeInstruction())
  {
    tesseract::common::Toolpath toolpath;
    for (const auto& sub_ci : ci)
    {
      if (!sub_ci.isCompositeInstruction())
        break;

      toolpath.push_back(toPoses(
          sub_ci.as<tesseract::command_language::CompositeInstruction>(), composite_mi, env, state, *state_solver));
    }
    return toolpath;
  }

  tesseract::common::Toolpath toolpath;
  toolpath.push_back(toPoses(ci, composite_mi, env, state, *state_solver));

  return toolpath;
}

tesseract::common::Toolpath toToolpath(const tesseract::command_language::MoveInstructionPoly& mi,
                                       const tesseract::environment::Environment& env)
{
  tesseract::common::Toolpath toolpath;
  tesseract::common::VectorIsometry3d poses;

  tesseract::scene_graph::StateSolver::UPtr state_solver = env.getStateSolver();
  tesseract::scene_graph::SceneState state = env.getState();

  // Assume all the plan instructions have the same manipulator as the composite
  assert(!mi.getManipulatorInfo().empty());
  const tesseract::common::ManipulatorInfo& composite_mi = mi.getManipulatorInfo();
  tesseract::common::ManipulatorInfo manip_info = composite_mi.getCombined(mi.getManipulatorInfo());

  // Extract TCP
  Eigen::Isometry3d tcp_offset = env.findTCPOffset(manip_info);

  // Calculate pose
  poses.push_back(
      calcPose(mi.getWaypoint(), manip_info.working_frame, manip_info.tcp_frame, tcp_offset, state, *state_solver));

  toolpath.push_back(poses);
  return toolpath;
}

void assignCurrentStateAsSeed(tesseract::command_language::CompositeInstruction& composite_instructions,
                              const tesseract::environment::Environment& env)
{
  std::unordered_map<std::string, tesseract::common::JointState> manip_joint_state;
  tesseract::scene_graph::SceneState state = env.getState();
  const tesseract::common::ManipulatorInfo& global_mi = composite_instructions.getManipulatorInfo();

  std::vector<std::reference_wrapper<tesseract::command_language::InstructionPoly>> mv_instructions =
      composite_instructions.flatten(tesseract::command_language::moveFilter);
  for (auto& i : mv_instructions)
  {
    auto& mvi = i.get().as<tesseract::command_language::MoveInstructionPoly>();
    if (mvi.getWaypoint().isCartesianWaypoint())
    {
      auto& cwp = mvi.getWaypoint().as<tesseract::command_language::CartesianWaypointPoly>();
      tesseract::common::ManipulatorInfo mi = global_mi.getCombined(mvi.getManipulatorInfo());
      auto it = manip_joint_state.find(mi.manipulator);
      if (it != manip_joint_state.end())
      {
        cwp.setSeed(it->second);
      }
      else
      {
        std::vector<tesseract::common::JointId> joint_ids = env.getGroupJointIds(mi.manipulator);
        Eigen::VectorXd jv = state.getJointValues(joint_ids);
        tesseract::common::JointState seed(joint_ids, jv);
        manip_joint_state[mi.manipulator] = seed;
        cwp.setSeed(seed);
      }
    }
  }
}

bool formatProgramHelper(tesseract::command_language::CompositeInstruction& composite_instructions,
                         const tesseract::environment::Environment& env,
                         const tesseract::common::ManipulatorInfo& manip_info,
                         std::unordered_map<std::string, std::vector<tesseract::common::JointId>>& manip_joint_ids)
{
  bool format_required = false;
  for (auto& i : composite_instructions)
  {
    if (i.isCompositeInstruction())
    {
      if (formatProgramHelper(
              i.as<tesseract::command_language::CompositeInstruction>(), env, manip_info, manip_joint_ids))
        format_required = true;
    }
    else if (i.isMoveInstruction())
    {
      auto& base_instruction = i.as<tesseract::command_language::MoveInstructionPoly>();
      tesseract::common::ManipulatorInfo mi = manip_info.getCombined(base_instruction.getManipulatorInfo());

      std::vector<tesseract::common::JointId> joint_ids;
      auto it = manip_joint_ids.find(mi.manipulator);
      if (it == manip_joint_ids.end())
      {
        joint_ids = env.getGroupJointIds(mi.manipulator);
        manip_joint_ids[mi.manipulator] = joint_ids;
      }
      else
      {
        joint_ids = it->second;
      }

      auto& wp = base_instruction.getWaypoint();
      if (wp.isStateWaypoint() || wp.isJointWaypoint() || wp.isCartesianWaypoint())
      {
        if (formatJointPosition(joint_ids, base_instruction.getWaypoint()))
          format_required = true;
      }
    }
  }
  return format_required;
}

bool formatProgram(tesseract::command_language::CompositeInstruction& composite_instructions,
                   const tesseract::environment::Environment& env)
{
  std::unordered_map<std::string, std::vector<tesseract::common::JointId>> manip_joint_ids;
  bool format_required = false;
  tesseract::common::ManipulatorInfo mi = composite_instructions.getManipulatorInfo();

  if (formatProgramHelper(composite_instructions, env, mi, manip_joint_ids))
    format_required = true;

  return format_required;
}

namespace
{
/** @brief A program flattened into the joint ids and joint trajectory that checkTrajectory consumes */
struct FlattenedProgram
{
  std::vector<tesseract::common::JointId> joint_ids;
  tesseract::common::TrajArray traj;
};

const tesseract::command_language::WaypointPoly&
waypointAt(const std::vector<std::reference_wrapper<const tesseract::command_language::InstructionPoly>>& mi,
           std::size_t i)
{
  return mi[i].get().as<tesseract::command_language::MoveInstructionPoly>().getWaypoint();
}

/** @throws DuplicateJointIdsError if @p ids names a joint more than once */
void checkNoDuplicateJointIds(std::size_t waypoint_index, const std::vector<tesseract::common::JointId>& ids)
{
  for (auto it = ids.begin(); it != ids.end(); ++it)
  {
    if (std::find(std::next(it), ids.end(), *it) != ids.end())
      throw DuplicateJointIdsError(waypoint_index, ids, *it);
  }
}

/**
 * @brief Write waypoint @p waypoint_index's values into the same row of @p flat.traj, in @p flat.joint_ids order.
 *
 * @p flat.joint_ids must already be free of duplicates. The waypoint must name exactly that set of joints, in any
 * order: same size, no duplicates and every reference id present, which together make it a permutation.
 *
 * @throws JointPositionSizeError if the waypoint does not hold one value per joint id
 * @throws DuplicateJointIdsError if the waypoint names a joint more than once
 * @throws InconsistentJointIdsError if the waypoint names a different set of joints than @p flat.joint_ids
 */
void writeWaypointRow(FlattenedProgram& flat,
                      std::size_t waypoint_index,
                      const tesseract::command_language::WaypointPoly& wp)
{
  const std::vector<tesseract::common::JointId>& ids = getJointIds(wp);
  const Eigen::VectorXd& position = getJointPosition(wp);
  if (position.size() != static_cast<Eigen::Index>(ids.size()))
    throw JointPositionSizeError(waypoint_index, ids.size(), static_cast<std::size_t>(position.size()));

  const auto row = static_cast<Eigen::Index>(waypoint_index);
  if (ids == flat.joint_ids)
  {
    flat.traj.row(row) = position.transpose();
    return;
  }

  checkNoDuplicateJointIds(waypoint_index, ids);
  if (ids.size() != flat.joint_ids.size())
    throw InconsistentJointIdsError(waypoint_index, flat.joint_ids, ids);

  for (std::size_t j = 0; j < flat.joint_ids.size(); ++j)
  {
    const auto it = std::find(ids.begin(), ids.end(), flat.joint_ids[j]);
    if (it == ids.end())
      throw InconsistentJointIdsError(waypoint_index, flat.joint_ids, ids);
    flat.traj(row, static_cast<Eigen::Index>(j)) = position(static_cast<Eigen::Index>(std::distance(ids.begin(), it)));
  }
}

/**
 * @brief Flatten a program's move instructions into one joint trajectory.
 *
 * The trajectory has one row per move instruction, so step indices match the program's. START_ONLY and END_ONLY
 * check one state, so only the first (START_ONLY) or last (END_ONLY) waypoint is read and gives the joint ids; the
 * other rows are NaN because checkTrajectory does not read them in those modes, and other waypoints need not be
 * seeded or name the same joints. Every other mode reads every waypoint: each must name the same set of joints as the
 * first, and a waypoint naming them in another order has its values reordered to the first waypoint's order.
 *
 * @param mi The program's move instructions, at least one
 * @param mode The check_program_mode the trajectory will be checked with
 * @throws DuplicateJointIdsError if a read waypoint names a joint more than once
 * @throws InconsistentJointIdsError if a read waypoint names a different set of joints than the first
 * @throws JointPositionSizeError if a read waypoint does not hold one value per joint id
 */
FlattenedProgram
flattenProgram(const std::vector<std::reference_wrapper<const tesseract::command_language::InstructionPoly>>& mi,
               tesseract::collision::CollisionCheckProgramType mode)
{
  const bool start_only = (mode == tesseract::collision::CollisionCheckProgramType::START_ONLY);
  const bool end_only = (mode == tesseract::collision::CollisionCheckProgramType::END_ONLY);
  const std::size_t reference = end_only ? mi.size() - 1 : 0;

  FlattenedProgram flat;
  flat.joint_ids = getJointIds(waypointAt(mi, reference));
  checkNoDuplicateJointIds(reference, flat.joint_ids);
  const auto num_rows = static_cast<Eigen::Index>(mi.size());
  const auto num_joints = static_cast<Eigen::Index>(flat.joint_ids.size());

  if (start_only || end_only)
  {
    flat.traj.setConstant(num_rows, num_joints, std::numeric_limits<double>::quiet_NaN());
    writeWaypointRow(flat, reference, waypointAt(mi, reference));
    return flat;
  }

  flat.traj.resize(num_rows, num_joints);
  for (std::size_t i = 0; i < mi.size(); ++i)
    writeWaypointRow(flat, i, waypointAt(mi, i));
  return flat;
}

/** @brief The kind of check a contact report describes, which fixes its wording and whether it shows one or two states
 */
enum class ContactReportKind : std::uint8_t
{
  DISCRETE,
  CONTINUOUS
};

/**
 * @brief Log one debug report per colliding substep, naming the joints.
 *
 * checkTrajectory logs these reports itself only for START_ONLY and END_ONLY, so they are rebuilt here from the
 * results for every other mode. Does nothing unless debug logging is enabled.
 */
void logContactReports(const tesseract::collision::ContactTrajectoryResults& results,
                       const tesseract::collision::CollisionCheckConfig& config,
                       ContactReportKind kind)
{
  if (!tesseract::common::isLogLevelEnabled(spdlog::level::debug))
    return;

  if (config.check_program_mode == tesseract::collision::CollisionCheckProgramType::START_ONLY ||
      config.check_program_mode == tesseract::collision::CollisionCheckProgramType::END_ONLY)
    return;

  const char* label = (kind == ContactReportKind::CONTINUOUS) ? "Continuous" : "Discrete";
  for (const auto& step : results.steps)
  {
    for (const auto& substep : step.substeps)
    {
      if (!substep)
        continue;

      std::stringstream ss;
      ss << label << " collision detected at step: " << step.step << " of " << (results.total_steps - 1);
      if (step.total_substeps > 1)
        ss << " substep: " << substep.substep;
      ss << "\n     Names:";
      for (const auto& id : results.joint_ids)
        ss << " " << id.name();

      if (kind == ContactReportKind::CONTINUOUS)
        ss << "\n    State0: " << substep.state0.transpose() << "\n    State1: " << substep.state1.transpose() << "\n";
      else
        ss << "\n    State: " << substep.state0.transpose() << "\n";

      TESSERACT_LOG_DEBUG("{}", ss.str());
    }
  }
}
}  // namespace

tesseract::collision::ContactTrajectoryResults
contactCheckProgram(std::vector<tesseract::collision::ContactResultMap>& contacts,
                    tesseract::collision::ContinuousContactManager& manager,
                    const tesseract::scene_graph::StateSolver& state_solver,
                    const tesseract::command_language::CompositeInstruction& program,
                    const tesseract::collision::CollisionCheckConfig& config)
{
  if (config.type != tesseract::collision::CollisionEvaluatorType::CONTINUOUS &&
      config.type != tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS)
    throw std::runtime_error("contactCheckProgram was given an CollisionEvaluatorType that is inconsistent with the "
                             "ContactManager type (Continuous)");

  const std::vector<std::reference_wrapper<const tesseract::command_language::InstructionPoly>> mi =
      program.flatten(tesseract::command_language::moveFilter);

  if (mi.size() < 2)
    throw std::runtime_error("contactCheckProgram was given continuous contact manager with a trajectory that only has "
                             "one state.");

  const FlattenedProgram flat = flattenProgram(mi, config.check_program_mode);
  tesseract::collision::ContactTrajectoryResults results =
      tesseract::environment::checkTrajectory(contacts, manager, state_solver, flat.joint_ids, flat.traj, config);
  logContactReports(results, config, ContactReportKind::CONTINUOUS);
  return results;
}

tesseract::collision::ContactTrajectoryResults
contactCheckProgram(std::vector<tesseract::collision::ContactResultMap>& contacts,
                    tesseract::collision::DiscreteContactManager& manager,
                    const tesseract::scene_graph::StateSolver& state_solver,
                    const tesseract::command_language::CompositeInstruction& program,
                    const tesseract::collision::CollisionCheckConfig& config)
{
  if (config.type != tesseract::collision::CollisionEvaluatorType::DISCRETE &&
      config.type != tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE)
    throw std::runtime_error("contactCheckProgram was given an CollisionEvaluatorType that is inconsistent with the "
                             "ContactManager type (Discrete)");

  const std::vector<std::reference_wrapper<const tesseract::command_language::InstructionPoly>> mi =
      program.flatten(tesseract::command_language::moveFilter);

  if (mi.empty())
    throw std::runtime_error("contactCheckProgram was given discrete contact manager with empty trajectory.");

  const FlattenedProgram flat = flattenProgram(mi, config.check_program_mode);
  tesseract::collision::ContactTrajectoryResults results =
      tesseract::environment::checkTrajectory(contacts, manager, state_solver, flat.joint_ids, flat.traj, config);
  logContactReports(results, config, ContactReportKind::DISCRETE);
  return results;
}

}  // namespace tesseract::motion_planners
