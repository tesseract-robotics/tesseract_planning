/**
 * @file ompl_solver_config.h
 * @brief Tesseract OMPL solver config
 *
 * @author Levi Armstrong
 * @date June 18, 2020
 *
 * @copyright Copyright (c) 2020, Southwest Research Institute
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
#ifndef TESSERACT_MOTION_PLANNERS_OMPL_OMPL_SOLVER_CONFIG_H
#define TESSERACT_MOTION_PLANNERS_OMPL_OMPL_SOLVER_CONFIG_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/fwd.h>

namespace tesseract::motion_planners
{
struct OMPLPlannerConfigurator;

/**
 * @brief Ends the optimize loop once the best path cost stops improving.
 *
 * A port of ompl::base::CostConvergenceTerminationCondition (OMPL 1.7). It keeps a cumulative moving average of the
 * best path cost over the last @ref solutions_window solutions and ends the loop once @ref solutions_window solutions
 * were seen and a new solution moves that average by less than a relative @ref epsilon.
 *
 * It is fed exact solution costs from two sources, while OMPLSolverConfig::optimize is set:
 * - During a solve, every solution a planner reports through the problem definition's intermediate-solution
 *   callback, and the solve ends as soon as the average converges. Of the planners OMPLPlannerType names, RRTstar,
 *   BITstar, AITstar and EITstar report (OMPL 1.7 RRTstar.cpp:513-526, BITstar.cpp:965-973, AITstar.cpp:1163-1168,
 *   EITstar.cpp:1064-1069); each reports only solutions that reach the goal. So an anytime planner that spends the
 *   whole planning time in one solve is cut short once its cost converges.
 * - After a solve in which no planner reported a solution, the best exact path cost, once. This feeds the planners
 *   that report nothing (SBL, EST, LBKPIECE1, BKPIECE1, KPIECE1, BiTRRT, RRT, RRTConnect, TRRT, SPARS, and before
 *   OMPL 2.0.3 also PRM, PRMstar and LazyPRMstar). A solution already reported in that solve is not fed again.
 *
 * While it is set, the problem definition's intermediate-solution callback is replaced for the solve by one that feeds
 * this test and then calls the callback set before; that callback is restored afterwards, also when the solve throws.
 * With RRTstar this has a side effect of OMPL's: with any callback set, RRTstar skips a sample equal to its nearest
 * tree state (RRTstar.cpp:268). With several planners, the reports of all of them feed the one average. Once
 * converged it stays converged. Like OMPL's condition, it assumes positive path costs.
 */
struct OMPLCostConvergence
{
  /**
   * @brief Number of solutions the moving average spans, and the minimum number before convergence can be declared.
   * @details Default from OMPL 1.7 CostConvergenceTerminationCondition.h:58. Must be at least 1.
   */
  std::size_t solutions_window{ 10 };

  /**
   * @brief Relative change of the moving average below which the cost has converged (dimensionless fraction).
   * @details Default from OMPL 1.7 CostConvergenceTerminationCondition.h:59. Must be positive and finite.
   */
  double epsilon{ 0.1 };

  bool operator==(const OMPLCostConvergence& rhs) const;
  bool operator!=(const OMPLCostConvergence& rhs) const;
};

struct OMPLSolverConfig
{
  using Ptr = std::shared_ptr<OMPLSolverConfig>;
  using ConstPtr = std::shared_ptr<const OMPLSolverConfig>;
  using UPtr = std::unique_ptr<OMPLSolverConfig>;
  using ConstUPtr = std::unique_ptr<const OMPLSolverConfig>;

  virtual ~OMPLSolverConfig() = default;

  /** @brief Max planning time allowed in seconds */
  double planning_time = 5.0;

  /**
   * @brief With @ref optimize, the optimize loop stops between solves once the problem definition holds this many
   * solutions, an exact one among them, after a solve that returned before the deadline, and reports MAX_SOLUTIONS
   * (see OMPLTerminationReason for the precedence). A solve that ran to the deadline never reports it, whatever the
   * count. Without @ref optimize it is unused.
   */
  int max_solutions = 10;

  /**
   * @brief Simplify trajectory.
   *
   * Note: If set to true it ignores n_output_states and returns the simplest trajectory.
   */
  bool simplify = false;

  /**
   * @brief Maximum time in seconds to spend simplifying the solution path.
   *
   * Only used when @ref simplify is true.
   *   - If <= 0 (default) the simplification runs to completion
   *     (ompl::geometric::SimpleSetup::simplifySolution() -> PathSimplifier::simplifyMax), applying every
   *     simplification step until done. This yields the most simplified path but is unbounded in time.
   *   - If > 0 the simplification is time bounded (ompl::geometric::SimpleSetup::simplifySolution(double)),
   *     trading some path quality for a predictable upper bound on simplification time.
   */
  double simplify_time = 0.0;

  /**
   * @brief This uses all available planning time to create the most optimized trajectory given the objective function.
   *
   * This is required because not all OMPL planners are optimize graph planners. If the planner you choose is an
   * optimize graph planner then setting this to true has no affect. In the case of non-optimize planners they still
   * use the OptimizeObjective function but only when searching the graph to find the most optimize solution based
   * on the provided optimize objective function. In the case of these type of planners like RRT and RRTConnect if set
   * to true it will leverage all planning time to keep finding solutions up to your max solutions count to find the
   * most optimal solution.
   */
  bool optimize = true;

  /**
   * @brief The planner configurators
   *
   * This defaults to two RRTConnectConfigurator
   *
   * This will create a new thread for each planner configurator provided.
   */
  std::vector<std::shared_ptr<const OMPLPlannerConfigurator>> planners;

  /**
   * @brief End the solve once the best exact solution's cost is at least as good as this value (objective cost
   * units), and report COST_THRESHOLD.
   *
   * "At least as good" uses the objective's own isCostBetterThan, so it also holds for maximizing objectives.
   * Unset (the default) disables it. Requires @ref optimize; a solve with this set and @ref optimize false fails.
   *
   * Where it is checked:
   * - Inside a planner's own solve. For the duration of the solve, the planners see the profile's objective
   *   wrapped so that its isSatisfied() also accepts a cost that meets the threshold. A planner that checks
   *   isSatisfied() while it optimizes (RRTstar, PRMstar, LazyPRMstar, PRM, SPARS) therefore ends its solve as soon
   *   as its best cost meets the threshold, instead of running to the deadline. The profile's objective is restored
   *   afterwards. This needs an objective on the profile: without one, only the check below applies.
   * - After every solve of the optimize loop, on the best solution, whether or not that solve ran to the deadline.
   *   Only an exact solution meets it. Its place in the precedence of reasons is given on OMPLTerminationReason.
   *
   * Ranking: a planner that reports its solution as optimized marks it so when the wrapped isSatisfied() accepts it,
   * and OMPL ranks optimized solutions ahead of all others whatever their cost (ompl::base::PlannerSolution::operator<,
   * OMPL 1.7 ProblemDefinition.cpp:156). With this set and mixed planners, a threshold-meeting solution therefore
   * ranks ahead of a cheaper one from another planner, and the returned path may not be the cheapest found.
   */
  std::optional<double> cost_threshold;

  /**
   * @brief End the optimize loop once the best path cost converges, see OMPLCostConvergence.
   *
   * Unset (the default) disables it. Requires @ref optimize; a solve with this set and @ref optimize false fails.
   * Converged is reported as COST_CONVERGED whether convergence cut the solve short or the deadline ended the solve in
   * which it converged; its place in the precedence of reasons is given on OMPLTerminationReason.
   */
  std::optional<OMPLCostConvergence> cost_convergence;

  bool operator==(const OMPLSolverConfig& rhs) const;
  bool operator!=(const OMPLSolverConfig& rhs) const;
};

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_OMPL_OMPL_SOLVER_CONFIG_H
