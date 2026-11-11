/**
 * @file ompl_motion_planner.h
 * @brief Tesseract OMPL motion planner.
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
#ifndef TESSERACT_MOTION_PLANNERS_OMPL_MOTION_PLANNER_H
#define TESSERACT_MOTION_PLANNERS_OMPL_MOTION_PLANNER_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <functional>
#include <string>
#include <boost/uuid/uuid.hpp>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/planner.h>
#include <tesseract/common/fwd.h>
#include <tesseract/kinematics/fwd.h>
#include <tesseract/common/eigen_types.h>
#include <tesseract/common/types.h>

namespace tesseract::motion_planners
{
/**
 * @brief Why the OMPL solve of one planned segment ended.
 *
 * OMPLMotionPlanner::solve reports one per planned segment in a successful response's message, see
 * OMPLMotionPlanner::solve. The string form of each value (toString) is its enumerator name.
 *
 * A token names the check that ended the loop, not the outcome: only the response's success says the goal was
 * reached. OBJECTIVE_SATISFIED is also reported on a failed solve, where the best solution may be approximate.
 * MAX_SOLUTIONS is reported on a failed solve only when the planner returned before the deadline holding
 * approximate solutions alone; a failed solve that ran to the deadline reports TIME_LIMIT.
 */
enum class OMPLTerminationReason
{
  /** @brief OMPLSolverConfig::optimize is false and the first exact solution ended the solve */
  FIRST_SOLUTION,
  /** @brief OMPLSolverConfig::optimize is true but the problem has no optimization objective */
  NO_OBJECTIVE,
  /**
   * @brief The optimization objective's own isSatisfied() accepted the best path cost. That solution may be
   * approximate on a failed solve: the token does not mean the goal was reached.
   */
  OBJECTIVE_SATISFIED,
  /**
   * @brief The best exact solution's cost is at least as good as OMPLSolverConfig::cost_threshold, and the solve
   * ended before the deadline (see OMPLSolverConfig::cost_threshold)
   */
  COST_THRESHOLD,
  /**
   * @brief OMPLSolverConfig::cost_convergence found that the best path cost stopped improving, and the solve
   * ended before the deadline. It counts exact solutions only.
   */
  COST_CONVERGED,
  /**
   * @brief The problem definition holds OMPLSolverConfig::max_solutions solutions, and the solve ended before the
   * deadline. Approximate solutions count too, so on a failed solve the token does not mean the goal was reached.
   */
  MAX_SOLUTIONS,
  /**
   * @brief OMPLSolverConfig::planning_time elapsed. Also reported when a solve that ran to the deadline met the cost
   * threshold, converged or reached max_solutions: an anytime planner (AIT*, EIT*) files every improvement into the
   * problem definition within one solve that only the deadline ends.
   */
  TIME_LIMIT,
};

/** @brief The token of a termination reason: its enumerator name, e.g. "COST_CONVERGED" */
std::string toString(OMPLTerminationReason reason);

/**
 * @brief The termination reason a token names (the inverse of toString)
 * @throws std::invalid_argument if the token names no termination reason
 */
OMPLTerminationReason terminationReasonFromString(const std::string& token);

/**
 * @brief This planner is intended to provide an easy to use interface to OMPL for freespace planning. It is made to
 * take a start and end point and automate the generation of the OMPL problem.
 */
class OMPLMotionPlanner : public MotionPlanner
{
public:
  /** @brief Construct a planner */
  OMPLMotionPlanner(std::string name);

  /**
   * @brief Sets up the OMPL problem then solves. It is intended to simplify setting up
   * and solving freespace motion problems.
   *
   * This planner runs its planners in parallel, one thread each, and supports being called multiple times. So you are
   * able to setConfiguration and keep calling solve and with each solve it will continue to build the existing planner
   * graph. If you want to start with a clean graph you must call setConfiguration() before calling solve again.
   *
   * This planner (and the associated config passed to the setConfiguration) does not expose all of the available
   * configuration data in OMPL. This is done to simplify the interface. However, many problems may require more
   * specific setups. In that case, the source code for this planner may be used as an example.
   *
   * Note: This does not use the request information because everything is provided by config parameter
   *
   * On success the response message is "Found valid solution (termination: <TOKEN>[, <TOKEN>...])" with one
   * OMPLTerminationReason token (toString) per planned segment, in program order. When no segment needed planning
   * the message is "Found valid solution".
   *
   * An exception thrown on a planner thread (for example by a user-supplied optimization objective) is rethrown
   * here, unchanged, after every planner thread of that segment has stopped. The first exception stops the other
   * planners of the segment. This includes ompl::Exception: ompl::tools::ParallelPlan, used before, logged and
   * swallowed it and let the other planners keep planning, so a segment another planner could have planned now
   * throws instead.
   *
   * @param response The results of OMPL.
   * @param check_type The type of validation check to be performed on the planned trajectory
   * @param verbose Flag for printing more detailed planning information
   * @return true if valid solution was found
   */
  PlannerResponse solve(const PlannerRequest& request) const override;

  bool terminate() override;

  void clear() override;

  std::unique_ptr<MotionPlanner> clone() const override;

protected:
  /**
   * @brief This a utility function for assigning the trajectory to the results data structure
   * @param output The results data structure to update
   * @param start_uuid The start uuid of the provided trajectory
   * @param end_uuid The end uuid of the provided trajectory
   * @param start_index The start index to begin search for start uuid
   * @param joint_ids The joint IDs
   * @param traj The provided trajectory
   * @param format_result_as_input Indicate if the result should be formated as input
   * @return The start index for the next segment
   */
  static long assignTrajectory(tesseract::command_language::CompositeInstruction& output,
                               boost::uuids::uuid start_uuid,
                               boost::uuids::uuid end_uuid,
                               long start_index,
                               const std::vector<tesseract::common::JointId>& joint_ids,
                               const tesseract::common::TrajArray& traj,
                               bool format_result_as_input);
};

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_OMPL_MOTION_PLANNER_H
