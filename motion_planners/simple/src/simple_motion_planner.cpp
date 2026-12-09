/**
 * @file simple_motion_planner.cpp
 * @brief The simple planner is meant to be a tool for assigning values to the seed. The planner simply loops over all
 * of the MoveInstructions and then calls the appropriate function from the profile. These functions do not depend on
 * the seed, so this may be used to initialize the seed appropriately using e.g. linear interpolation.
 *
 * @author Matthew Powelson
 * @date July 23, 2020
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
#include <tesseract/common/logging.h>
#include <algorithm>
#include <cassert>
#include <optional>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/simple/simple_motion_planner.h>
#include <tesseract/motion_planners/simple/joint_state_outside_limits_error.h>
#include <tesseract/motion_planners/simple/interpolation.h>
#include <tesseract/motion_planners/simple/profile/simple_planner_profile.h>
#include <tesseract/motion_planners/simple/profile/simple_planner_lvs_no_ik_move_profile.h>
#include <tesseract/motion_planners/types.h>
#include <tesseract/motion_planners/planner_utils.h>

#include <tesseract/common/joint_state.h>
#include <tesseract/common/kinematic_limits.h>
#include <tesseract/common/profile_dictionary.h>

#include <tesseract/kinematics/joint_group.h>

#include <tesseract/environment/environment.h>

#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/waypoint_poly.h>
#include <tesseract/command_language/poly/cartesian_waypoint_poly.h>
#include <tesseract/command_language/poly/joint_waypoint_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/command_language/utils.h>

constexpr auto SOLUTION_FOUND{ "Found valid solution" };
constexpr auto ERROR_INVALID_INPUT{ "Failed invalid input: " };
constexpr auto FAILED_TO_FIND_VALID_SOLUTION{ "Failed to find valid solution: " };

namespace tesseract::motion_planners
{
namespace
{
/**
 * @brief Deviation past a joint limit accepted as numerical residue of interpolation [rad, or m for prismatic joints]
 * @details The input states are checked against the limits before planning, so interpolating between them can only
 * leave a state outside the limits by floating point residue. This is the bound the TrajOpt planners assert on their
 * output before clamping it (trajopt_motion_planner.cpp, trajopt_ifopt_motion_planner.cpp).
 */
constexpr double INTERPOLATION_RESIDUE_TOLERANCE{ 1e-4 };

/**
 * @brief The limits of the given joints, in the order of joint_ids
 * @throws std::runtime_error if a joint is not part of the manipulator or the sizes differ
 */
Eigen::MatrixX2d getJointLimits(const std::vector<tesseract::common::JointId>& joint_ids,
                                const Eigen::Ref<const Eigen::VectorXd>& position,
                                const tesseract::kinematics::JointGroup& manip)
{
  if (static_cast<Eigen::Index>(joint_ids.size()) != position.size())
    throw std::runtime_error("SimpleMotionPlanner: joint state has " + std::to_string(joint_ids.size()) +
                             " joint names but " + std::to_string(position.size()) + " values");

  const std::vector<tesseract::common::JointId>& manip_joint_ids = manip.getJointIds();
  const Eigen::MatrixX2d& manip_limits = manip.getLimits().joint_limits;
  Eigen::MatrixX2d limits(static_cast<Eigen::Index>(joint_ids.size()), 2);
  for (std::size_t i = 0; i < joint_ids.size(); ++i)
  {
    const auto it = std::find(manip_joint_ids.begin(), manip_joint_ids.end(), joint_ids[i]);
    if (it == manip_joint_ids.end())
      throw std::runtime_error("SimpleMotionPlanner: joint '" + joint_ids[i].name() + "' is not part of manipulator '" +
                               manip.getName() + "'");

    limits.row(static_cast<Eigen::Index>(i)) = manip_limits.row(std::distance(manip_joint_ids.begin(), it));
  }
  return limits;
}

/**
 * @brief The joints whose value lies outside its limits
 * @param max_diff Deviation past a limit that is accepted; std::nullopt for the default of satisfiesLimits
 */
std::vector<JointLimitViolation> findLimitViolations(const std::vector<tesseract::common::JointId>& joint_ids,
                                                     const Eigen::Ref<const Eigen::VectorXd>& position,
                                                     const Eigen::Ref<const Eigen::MatrixX2d>& limits,
                                                     std::optional<double> max_diff)
{
  std::vector<JointLimitViolation> violations;
  for (Eigen::Index i = 0; i < position.size(); ++i)
  {
    const bool satisfied =
        max_diff.has_value() ?
            tesseract::common::satisfiesLimits<double>(position.segment(i, 1), limits.middleRows(i, 1), *max_diff) :
            tesseract::common::satisfiesLimits<double>(position.segment(i, 1), limits.middleRows(i, 1));
    if (!satisfied)
      violations.push_back({ joint_ids[static_cast<std::size_t>(i)].name(), position(i), limits(i, 0), limits(i, 1) });
  }
  return violations;
}

/** @brief Describe the state of a move instruction for error messages */
std::string describeState(const std::string& kind, std::size_t index, std::size_t count)
{
  std::string role{ "Joint state" };
  if (index == 0)
    role = "Start state";
  else if (index + 1 == count)
    role = "Goal state";
  return "SimpleMotionPlanner: " + role + " (" + kind + ", move instruction " + std::to_string(index) + ")";
}

/**
 * @brief Check that every joint state of the program lies within the joint limits
 * @details Covers joint and state waypoints and the seeds of Cartesian waypoints, which become planned states. The
 * planner interpolates from these states, so one outside the limits would propagate into the plan.
 * @throws JointStateOutsideLimitsError for the first state outside the limits
 */
void checkInputJointStates(const tesseract::command_language::CompositeInstruction& instructions,
                           const tesseract::kinematics::JointGroup& manip)
{
  const auto flattened = instructions.flatten(&tesseract::command_language::moveFilter);
  for (std::size_t k = 0; k < flattened.size(); ++k)
  {
    const auto& wp = flattened[k].get().as<tesseract::command_language::MoveInstructionPoly>().getWaypoint();
    const std::vector<tesseract::common::JointId>* joint_ids{ nullptr };
    const Eigen::VectorXd* position{ nullptr };
    std::string kind;
    if (wp.isJointWaypoint() || wp.isStateWaypoint())
    {
      joint_ids = &getJointIds(wp);
      position = &getJointPosition(wp);
      kind = wp.isJointWaypoint() ? "joint waypoint" : "state waypoint";
    }
    else if (wp.isCartesianWaypoint() && wp.as<tesseract::command_language::CartesianWaypointPoly>().hasSeed())
    {
      const tesseract::common::JointState& seed = wp.as<tesseract::command_language::CartesianWaypointPoly>().getSeed();
      joint_ids = &seed.joint_ids;
      position = &seed.position;
      kind = "seed of Cartesian waypoint";
    }
    else
    {
      continue;
    }

    const Eigen::MatrixX2d limits = getJointLimits(*joint_ids, *position, manip);
    std::vector<JointLimitViolation> violations = findLimitViolations(*joint_ids, *position, limits, std::nullopt);
    if (!violations.empty())
      throw JointStateOutsideLimitsError(describeState(kind, k, flattened.size()), std::move(violations));
  }
}

/**
 * @brief Clamp a planned joint state into the limits, accepting only numerical residue
 * @throws PlannedStateOutsideLimitsError if a joint lies further than INTERPOLATION_RESIDUE_TOLERANCE outside its
 * limits
 */
void enforcePlannedLimits(Eigen::Ref<Eigen::VectorXd> position,
                          const std::vector<tesseract::common::JointId>& joint_ids,
                          const tesseract::kinematics::JointGroup& manip,
                          std::size_t index)
{
  const Eigen::MatrixX2d limits = getJointLimits(joint_ids, position, manip);
  std::vector<JointLimitViolation> violations =
      findLimitViolations(joint_ids, position, limits, INTERPOLATION_RESIDUE_TOLERANCE);
  if (!violations.empty())
    throw PlannedStateOutsideLimitsError("SimpleMotionPlanner: Planned state (move instruction " +
                                             std::to_string(index) + ")",
                                         std::move(violations),
                                         INTERPOLATION_RESIDUE_TOLERANCE);

  tesseract::common::enforceLimits<double>(position, limits);
}
}  // namespace

SimpleMotionPlanner::SimpleMotionPlanner(std::string name) : MotionPlanner(std::move(name)) {}

bool SimpleMotionPlanner::terminate()
{
  TESSERACT_LOG_WARN("Termination of ongoing planning is not implemented yet");
  return false;
}

void SimpleMotionPlanner::clear() {}

std::unique_ptr<MotionPlanner> SimpleMotionPlanner::clone() const
{
  return std::make_unique<SimpleMotionPlanner>(name_);
}

PlannerResponse SimpleMotionPlanner::solve(const PlannerRequest& request) const
{
  PlannerResponse response;
  std::string reason;
  if (!checkRequest(request, reason))  // NOLINT
  {
    response.successful = false;
    response.message = std::string(ERROR_INVALID_INPUT) + reason;
    return response;
  }

  // Assume all the plan instructions have the same manipulator as the composite
  const std::string manipulator = request.instructions.getManipulatorInfo().manipulator;

  // Initialize
  tesseract::kinematics::JointGroup::ConstPtr manip = request.env->getJointGroup(manipulator);

  // Reject joint states outside the limits instead of planning from them
  try
  {
    checkInputJointStates(request.instructions, *manip);
  }
  catch (const std::exception& e)
  {
    TESSERACT_LOG_ERROR("{}", e.what());
    response.successful = false;
    response.message = std::string(ERROR_INVALID_INPUT) + e.what();
    return response;
  }

  // Start State
  tesseract::scene_graph::SceneState start_state = request.env->getState();

  // Create seed
  tesseract::command_language::CompositeInstruction seed;

  // Place holder for start instruction
  tesseract::command_language::MoveInstructionPoly null_instruction;

  // Process the instructions into the seed
  try
  {
    tesseract::command_language::MoveInstructionPoly start_instruction_copy = null_instruction;
    tesseract::command_language::MoveInstructionPoly start_instruction_seed_copy = null_instruction;
    seed = processCompositeInstruction(
        start_instruction_copy, start_instruction_seed_copy, request.instructions, start_state, request);
  }
  catch (std::exception& e)
  {
    TESSERACT_LOG_ERROR("SimplePlanner failed to generate problem: {}.", e.what());
    response.successful = false;
    response.message = std::string(FAILED_TO_FIND_VALID_SOLUTION) + e.what();
    return response;
  }

  // Fill out the response
  response.results = seed;

  // Clamp interpolation residue into the limits, and format as output if requested
  try
  {
    auto results_flattened = response.results.flatten(&tesseract::command_language::moveFilter);
    for (std::size_t k = 0; k < results_flattened.size(); ++k)
    {
      auto& mi = results_flattened[k].get().as<tesseract::command_language::MoveInstructionPoly>();
      if (mi.getWaypoint().isJointWaypoint() || mi.getWaypoint().isStateWaypoint())
      {
        Eigen::VectorXd jp = getJointPosition(mi.getWaypoint());
        enforcePlannedLimits(jp, getJointIds(mi.getWaypoint()), *manip, k);
        setJointPosition(mi.getWaypoint(), jp);

        if (!request.format_result_as_input)
        {
          tesseract::command_language::StateWaypointPoly swp = mi.createStateWaypoint();
          swp.setJointIds(getJointIds(mi.getWaypoint()));
          swp.setPosition(jp);
          mi.getWaypoint() = swp;
        }
      }
      else if (mi.getWaypoint().isCartesianWaypoint())
      {
        auto& cwp = mi.getWaypoint().as<tesseract::command_language::CartesianWaypointPoly>();
        if (cwp.hasSeed())
        {
          Eigen::VectorXd& jp = cwp.getSeed().position;
          enforcePlannedLimits(jp, cwp.getSeed().joint_ids, *manip, k);

          if (!request.format_result_as_input)
          {
            tesseract::command_language::StateWaypointPoly swp = mi.createStateWaypoint();
            swp.setJointIds(cwp.getSeed().joint_ids);
            swp.setPosition(jp);
            mi.getWaypoint() = swp;
          }
        }
      }
      else
        throw std::runtime_error("Unsupported waypoint type.");
    }
  }
  catch (const PlannedStateOutsideLimitsError& e)
  {
    TESSERACT_LOG_ERROR("{}", e.what());
    response.successful = false;
    response.message = std::string(FAILED_TO_FIND_VALID_SOLUTION) + e.what();
    return response;
  }

  // Return success
  response.successful = true;
  response.message = SOLUTION_FOUND;
  return response;
}

tesseract::command_language::CompositeInstruction
SimpleMotionPlanner::processCompositeInstruction(tesseract::command_language::MoveInstructionPoly& prev_instruction,
                                                 tesseract::command_language::MoveInstructionPoly& prev_seed,
                                                 const tesseract::command_language::CompositeInstruction& instructions,
                                                 const tesseract::scene_graph::SceneState& start_state,
                                                 const PlannerRequest& request) const
{
  tesseract::command_language::CompositeInstruction seed(instructions);
  seed.clear();

  for (std::size_t i = 0; i < instructions.size(); ++i)
  {
    const auto& instruction = instructions[i];

    if (instruction.isCompositeInstruction())
    {
      seed.push_back(processCompositeInstruction(prev_instruction,
                                                 prev_seed,
                                                 instruction.as<tesseract::command_language::CompositeInstruction>(),
                                                 start_state,
                                                 request));
    }
    else if (instruction.isMoveInstruction())
    {
      const auto& base_instruction = instruction.as<tesseract::command_language::MoveInstructionPoly>();
      if (prev_instruction.isNull())
      {
        const std::string manipulator = request.instructions.getManipulatorInfo().manipulator;
        tesseract::kinematics::JointGroup::ConstPtr manip = request.env->getJointGroup(manipulator);

        prev_instruction = base_instruction;
        auto& start_waypoint = prev_instruction.getWaypoint();
        if (start_waypoint.isJointWaypoint() || start_waypoint.isStateWaypoint())
        {
          assert(checkJointPositionFormat(manip->getJointIds(), start_waypoint));
        }
        else if (start_waypoint.isCartesianWaypoint())
        {
          if (!start_waypoint.as<tesseract::command_language::CartesianWaypointPoly>().hasSeed())
          {
            // Run IK to find solution closest to start
            KinematicGroupInstructionInfo info(
                prev_instruction, *request.env, request.instructions.getManipulatorInfo());
            auto start_seed = getClosestJointSolution(info, start_state.getJointValues(manip->getJointIds()));
            if (start_seed.size() != 0)
              start_waypoint.as<tesseract::command_language::CartesianWaypointPoly>().setSeed(
                  tesseract::common::JointState(manip->getJointIds(), start_seed));
          }
        }
        else
        {
          throw std::runtime_error("Unsupported waypoint type!");
        }
        prev_seed = prev_instruction;
        seed.push_back(prev_instruction);
        continue;
      }

      // Get the next plan instruction if it exists
      tesseract::command_language::InstructionPoly next_instruction;
      for (std::size_t n = i + 1; n < instructions.size(); ++n)
      {
        if (instructions[n].isMoveInstruction())
        {
          next_instruction = instructions[n];
          break;
        }
      }

      // If a path profile exists for the instruction it should use that instead of the termination profile
      SimplePlannerMoveProfile::ConstPtr move_profile;
      if (base_instruction.getPathProfile().empty())
      {
        move_profile = request.profiles->getProfile<SimplePlannerMoveProfile>(
            name_, base_instruction.getProfile(name_), std::make_shared<SimplePlannerLVSNoIKMoveProfile>());
      }
      else
      {
        move_profile = request.profiles->getProfile<SimplePlannerMoveProfile>(
            name_, base_instruction.getPathProfile(name_), std::make_shared<SimplePlannerLVSNoIKMoveProfile>());
      }

      if (!move_profile)
        throw std::runtime_error("SimpleMotionPlanner: Invalid profile");

      std::vector<tesseract::command_language::MoveInstructionPoly> instruction_seed =
          move_profile->generate(prev_instruction,
                                 prev_seed,
                                 base_instruction,
                                 next_instruction,
                                 request.env,
                                 request.instructions.getManipulatorInfo());

      // The data for the last instruction should be unchanged with exception to seed or tolerance joint state
      assert(instruction_seed.back().getMoveType() == base_instruction.getMoveType());
      assert(instruction_seed.back().getWaypoint().getType() == base_instruction.getWaypoint().getType());
      assert(instruction_seed.back().getPathProfile() == base_instruction.getPathProfile());
      assert(instruction_seed.back().getProfile() == base_instruction.getProfile());

      for (const auto& instr : instruction_seed)
        seed.push_back(instr);

      prev_instruction = base_instruction;
      prev_seed = instruction_seed.back();
    }
    else
    {
      seed.push_back(instruction);
    }
  }  // for (const auto& instruction : instructions)
  return seed;
}

}  // namespace tesseract::motion_planners
