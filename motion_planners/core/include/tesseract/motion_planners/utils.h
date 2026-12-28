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
#ifndef TESSERACT_MOTION_PLANNERS_UTILS_H
#define TESSERACT_MOTION_PLANNERS_UTILS_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/eigen_types.h>

#include <tesseract/collision/fwd.h>
#include <tesseract/state_solver/fwd.h>
#include <tesseract/environment/fwd.h>
#include <tesseract/command_language/fwd.h>

namespace tesseract::motion_planners
{
/**
 * @brief Extract toolpath from a instruction
 * @param instruction The instruction to extract toolpath
 * @param env The environment object used for getting kinematics and tcp information
 * @return A toolpath in world coordinate system
 */
tesseract::common::Toolpath toToolpath(const tesseract::command_language::InstructionPoly& instruction,
                                       const tesseract::environment::Environment& env);

/**
 * @brief Extract toolpath from a composite instruction
 * @param instruction The instruction to extract toolpath
 * @param env The environment object used for getting kinematics and tcp information
 * @return A toolpath in world coordinate system
 */
tesseract::common::Toolpath toToolpath(const tesseract::command_language::CompositeInstruction& ci,
                                       const tesseract::environment::Environment& env);

/**
 * @brief Extract toolpath from a move instruction
 * @param instruction The instruction to extract toolpath
 * @param env The environment object used for getting kinematics and tcp information
 * @return A toolpath in world coordinate system
 */
tesseract::common::Toolpath toToolpath(const tesseract::command_language::MoveInstructionPoly& mi,
                                       const tesseract::environment::Environment& env);

/**
 * @brief This will assign the current state as the seed for all cartesian waypoint
 * @param composite_instructions The input program
 * @param env The environment information
 */
void assignCurrentStateAsSeed(tesseract::command_language::CompositeInstruction& composite_instructions,
                              const tesseract::environment::Environment& env);

/**
 * @brief This formats the joint and state waypoints to align with the kinematics object
 * @param composite_instructions The input program to format
 * @param env The environment information
 * @return True if the program required formatting.
 */
bool formatProgram(tesseract::command_language::CompositeInstruction& composite_instructions,
                   const tesseract::environment::Environment& env);

/**
 * @brief Perform a continuous collision check over the program.
 *
 * The program's move instructions are flattened into one joint trajectory and checked with
 * tesseract::environment::checkTrajectory, so results follow its indexing: contacts has one entry per segment, and
 * an LVS step's total_substeps is the number of casts the walk visits.
 *
 * @param contacts A vector of ContactResultMap where each index corresponds to a segment of the trajectory
 * @param manager A continuous contact manager
 * @param state_solver The environment state solver
 * @param program The program to check for contacts
 * @param config CollisionCheckConfig used to specify collision check settings
 * @return ContactTrajectoryResults containing contact step/substep locations and joint values.
 * @throws InconsistentJointIdsError if the waypoints do not all name the same set of joints
 * @throws JointPositionSizeError if a waypoint does not hold one value per joint id
 */
tesseract::collision::ContactTrajectoryResults
contactCheckProgram(std::vector<tesseract::collision::ContactResultMap>& contacts,
                    tesseract::collision::ContinuousContactManager& manager,
                    const tesseract::scene_graph::StateSolver& state_solver,
                    const tesseract::command_language::CompositeInstruction& program,
                    const tesseract::collision::CollisionCheckConfig& config);

/**
 * @brief Perform a discrete collision check over the program.
 *
 * The program's move instructions are flattened into one joint trajectory and checked with
 * tesseract::environment::checkTrajectory, so results follow its indexing: contacts has one entry per trajectory
 * state, the final state included as its own entry and step, and an LVS step's total_substeps is the number of
 * sub-states the walk visits.
 *
 * @param contacts A vector of ContactResultMap where each index corresponds to a trajectory state
 * @param manager A discrete contact manager
 * @param state_solver The environment state solver
 * @param program The program to check for contacts
 * @param config CollisionCheckConfig used to specify collision check settings
 * @return ContactTrajectoryResults containing contact step/substep locations and joint values.
 * @throws InconsistentJointIdsError if the waypoints do not all name the same set of joints
 * @throws JointPositionSizeError if a waypoint does not hold one value per joint id
 */
tesseract::collision::ContactTrajectoryResults
contactCheckProgram(std::vector<tesseract::collision::ContactResultMap>& contacts,
                    tesseract::collision::DiscreteContactManager& manager,
                    const tesseract::scene_graph::StateSolver& state_solver,
                    const tesseract::command_language::CompositeInstruction& program,
                    const tesseract::collision::CollisionCheckConfig& config);

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_PLANNING_UTILS_H
