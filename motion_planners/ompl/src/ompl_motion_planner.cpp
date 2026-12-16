/**
 * @file ompl_motion_planner.cpp
 * @brief Tesseract OMPL motion planner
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
#include <tesseract/common/logging.h>
#include <ompl/base/OptimizationObjective.h>
#include <ompl/base/PlannerTerminationCondition.h>
#include <ompl/base/goals/GoalState.h>
#include <ompl/base/goals/GoalStates.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/util/Console.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/planner_utils.h>

#include <tesseract/motion_planners/ompl/ompl_motion_planner.h>
#include <tesseract/motion_planners/ompl/ompl_planner_configurator.h>
#include <tesseract/motion_planners/ompl/ompl_solver_config.h>
#include <tesseract/motion_planners/ompl/planner_validator_compatibility.h>
#include <tesseract/motion_planners/ompl/types.h>
#include <tesseract/motion_planners/ompl/utils.h>
#include <tesseract/motion_planners/ompl/profile/ompl_profile.h>
#include <tesseract/motion_planners/ompl/profile/ompl_real_vector_move_profile.h>
#include <tesseract/motion_planners/types.h>

#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/types.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/kinematic_group.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/environment/environment.h>

#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/waypoint_poly.h>
#include <tesseract/command_language/poly/cartesian_waypoint_poly.h>
#include <tesseract/command_language/poly/joint_waypoint_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/command_language/utils.h>

constexpr auto SOLUTION_FOUND{ "Found valid solution" };
constexpr auto ERROR_INVALID_INPUT{ "Failed invalid input: " };
constexpr auto ERROR_FAILED_TO_FIND_VALID_SOLUTION{ "Failed to find valid solution: " };
constexpr auto TERMINATION_PREFIX{ "termination: " };
constexpr auto ERROR_COST_TERMINATION_REQUIRES_OPTIMIZE{ "cost_threshold/cost_convergence require optimize = true" };
constexpr auto DEADLINE_REACHED_PREFIX{ " deadline_reached=" };
constexpr auto ERROR_CONVERGED_WITHOUT_EXACT_SOLUTION{ "OMPLMotionPlanner: a planner reported solutions through the "
                                                       "intermediate-solution callback until the cost "
                                                       "converged, but the problem definition holds no exact "
                                                       "solution" };

// The deadline of one parallel solve is polled on a separate thread every min(planning time / 100, 0.1 s), as
// ompl::tools::ParallelPlan::solve(double, ...) does (OMPL 1.7 src/ompl/tools/multiplan/src/ParallelPlan.cpp:82).
constexpr double DEADLINE_CHECKS_PER_SOLVE{ 100.0 };    // checks per solve (dimensionless), ParallelPlan.cpp:82
constexpr double MAX_DEADLINE_CHECK_INTERVAL_S{ 0.1 };  // s, ParallelPlan.cpp:82

using CachedSimpleSetups = std::vector<std::shared_ptr<ompl::geometric::SimpleSetup>>;
using CachedSimpleSetupsPtr = std::shared_ptr<CachedSimpleSetups>;

namespace tesseract::motion_planners
{
bool checkStartState(const ompl::base::ProblemDefinitionPtr& prob_def,
                     const Eigen::Ref<const Eigen::VectorXd>& state,
                     const OMPLStateExtractor& extractor)
{
  if (!(prob_def->getStartStateCount() >= 1))
    return false;

  for (unsigned i = 0; i < prob_def->getStartStateCount(); ++i)
    if (extractor(prob_def->getStartState(i)).isApprox(state, 1e-5))
      return true;

  return false;
}

bool checkGoalState(const ompl::base::ProblemDefinitionPtr& prob_def,
                    const Eigen::Ref<const Eigen::VectorXd>& state,
                    const OMPLStateExtractor& extractor)
{
  ompl::base::GoalPtr goal = prob_def->getGoal();
  if (goal->getType() == ompl::base::GoalType::GOAL_STATE)
    return extractor(prob_def->getGoal()->as<ompl::base::GoalState>()->getState()).isApprox(state, 1e-5);

  if (goal->getType() == ompl::base::GoalType::GOAL_STATES)
  {
    auto* goal_states = prob_def->getGoal()->as<ompl::base::GoalStates>();
    for (unsigned i = 0; i < goal_states->getStateCount(); ++i)
      if (extractor(goal_states->getState(i)).isApprox(state, 1e-5))
        return true;
  }
  else
  {
    TESSERACT_LOG_WARN("checkGoalStates: Unsupported Goal Type!");
    return true;
  }
  return false;
}

/** @brief Construct a basic planner */
OMPLMotionPlanner::OMPLMotionPlanner(std::string name) : MotionPlanner(std::move(name)) {}

bool OMPLMotionPlanner::terminate()
{
  TESSERACT_LOG_WARN("Termination of ongoing optimization is not implemented yet");
  return false;
}

namespace
{
/** @brief Every OMPLTerminationReason in declaration order, for the string conversions */
constexpr std::array<OMPLTerminationReason, 7> ALL_TERMINATION_REASONS{
  OMPLTerminationReason::FIRST_SOLUTION,      OMPLTerminationReason::NO_OBJECTIVE,
  OMPLTerminationReason::OBJECTIVE_SATISFIED, OMPLTerminationReason::COST_THRESHOLD,
  OMPLTerminationReason::COST_CONVERGED,      OMPLTerminationReason::MAX_SOLUTIONS,
  OMPLTerminationReason::TIME_LIMIT,
};

/**
 * @brief Why one segment's solve ended, and deadline_reached as OMPLMotionPlanner::solve defines it. TIME_LIMIT is
 * built only by timeLimit(), always with deadline_reached = true: the budget ran out by definition.
 */
class SegmentTermination
{
public:
  /** @brief The budget ran out without the best solution meeting any criterion */
  static SegmentTermination timeLimit() { return { OMPLTerminationReason::TIME_LIMIT, true }; }

  /**
   * @brief A criterion, the first solution or the missing objective ended the solve
   * @param deadline_reached Whether the planning budget had run out when the solve ended
   * @throws std::logic_error for TIME_LIMIT, which only timeLimit() builds
   */
  static SegmentTermination ended(OMPLTerminationReason reason, bool deadline_reached)
  {
    if (reason == OMPLTerminationReason::TIME_LIMIT)
      throw std::logic_error("OMPLMotionPlanner: TIME_LIMIT is built by SegmentTermination::timeLimit only");
    return { reason, deadline_reached };
  }

  /** @brief The segment's entry in the response message: "<TOKEN> deadline_reached=<true|false>" */
  std::string token() const
  {
    return toString(reason_) + DEADLINE_REACHED_PREFIX + (deadline_reached_ ? "true" : "false");
  }

private:
  SegmentTermination(OMPLTerminationReason reason, bool deadline_reached)
    : reason_(reason), deadline_reached_(deadline_reached)
  {
  }

  OMPLTerminationReason reason_;
  bool deadline_reached_;
};

/** @brief The outcome of planning one segment */
struct ParallelPlanResult
{
  bool success{ false };
  std::string message;
  /** @brief Why the solve ended; set on success, and on failure when the optimize loop ended */
  std::optional<SegmentTermination> termination;
};

/**
 * @brief Port of ompl::base::CostConvergenceTerminationCondition::processNewSolution
 * (OMPL 1.7 src/ompl/base/terminationconditions/src/CostConvergenceTerminationCondition.cpp:53-69), fed from two
 * sources, see OMPLCostConvergence:
 * - processReportedSolution: the problem definition's intermediate-solution callback, during a solve, from any planner
 *   thread, as the OMPL condition is fed.
 * - processSolveSolution: the optimize loop after a solve, for the planners that report no intermediate solutions. It
 *   feeds nothing when the callback fed this solve, so a reported solution is not counted twice.
 *
 * Once converged it stays converged, as the OMPL condition stays terminated. Thread-safe.
 */
class CostConvergenceMonitor
{
public:
  explicit CostConvergenceMonitor(const OMPLCostConvergence& config) : config_(config) {}

  /** @brief Start a solve of the optimize loop: no solution has been reported in it yet */
  void beginSolve()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    reports_this_solve_ = 0;
  }

  /** @brief Record a solution cost a planner reported during the solve (objective cost units) */
  void processReportedSolution(double solution_cost)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    ++reports_this_solve_;
    feed(solution_cost);
  }

  /** @brief Record the best path cost after a solve, unless a planner already reported a solution in that solve */
  void processSolveSolution(double solution_cost)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (reports_this_solve_ == 0)
      feed(solution_cost);
  }

  /** @brief Whether the moving average has converged; polled by the planner threads' termination condition */
  bool converged() const { return converged_.load(); }

private:
  /** @brief The OMPL rule; the caller holds mutex_ */
  void feed(double solution_cost)
  {
    ++solutions_;
    const std::size_t solutions = std::min(solutions_, config_.solutions_window);
    const double new_cost =
        ((static_cast<double>(solutions) - 1.0) * average_cost_ + solution_cost) / static_cast<double>(solutions);
    const double cost_lower_threshold = (1.0 - config_.epsilon) * average_cost_;
    const double cost_upper_threshold = (1.0 + config_.epsilon) * average_cost_;
    average_cost_ = new_cost;

    if (solutions == config_.solutions_window && average_cost_ > cost_lower_threshold &&
        average_cost_ < cost_upper_threshold)
      converged_.store(true);
  }

  OMPLCostConvergence config_;
  std::mutex mutex_;
  /** @brief Cumulative moving average of the path costs fed so far (objective cost units) */
  double average_cost_{ 0.0 };
  /** @brief Number of solutions fed so far */
  std::size_t solutions_{ 0 };
  /** @brief Number of solutions reported through the callback in the current solve */
  std::size_t reports_this_solve_{ 0 };
  std::atomic<bool> converged_{ false };
};

/**
 * @brief Sets a problem definition's intermediate-solution callback to one that feeds @p monitor and then calls the
 * callback set before, and restores that callback on destruction
 */
class ScopedConvergenceCallback
{
public:
  ScopedConvergenceCallback(ompl::base::ProblemDefinitionPtr pdef, CostConvergenceMonitor& monitor)
    : pdef_(std::move(pdef)), previous_(pdef_->getIntermediateSolutionCallback())
  {
    pdef_->setIntermediateSolutionCallback(
        [&monitor, previous = previous_](const ompl::base::Planner* planner,
                                         const std::vector<const ompl::base::State*>& states,
                                         const ompl::base::Cost cost) {
          monitor.processReportedSolution(cost.value());
          if (previous)
            previous(planner, states, cost);
        });
  }
  ~ScopedConvergenceCallback() { pdef_->setIntermediateSolutionCallback(previous_); }
  ScopedConvergenceCallback(const ScopedConvergenceCallback&) = delete;
  ScopedConvergenceCallback& operator=(const ScopedConvergenceCallback&) = delete;
  ScopedConvergenceCallback(ScopedConvergenceCallback&&) = delete;
  ScopedConvergenceCallback& operator=(ScopedConvergenceCallback&&) = delete;

private:
  ompl::base::ProblemDefinitionPtr pdef_;
  ompl::base::ReportIntermediateSolutionFn previous_;
};

/** @brief Whether @p cost is at least as good as @p threshold under @p objective (respects maximizing objectives) */
bool meetsCostThreshold(const ompl::base::OptimizationObjective& objective, double threshold, ompl::base::Cost cost)
{
  return !objective.isCostBetterThan(ompl::base::Cost(threshold), cost);
}

/**
 * @brief The objective the planners see while OMPLSolverConfig::cost_threshold is set: the profile's objective,
 * except that isSatisfied() also accepts a cost that meets the threshold.
 *
 * A planner that checks its objective's isSatisfied() inside its own solve (RRTstar, PRMstar, LazyPRMstar, PRM,
 * SPARS) therefore ends that solve once its best cost meets the threshold, as it would for the objective's own cost
 * threshold. Every other member forwards to the wrapped objective.
 */
class CostThresholdObjective : public ompl::base::OptimizationObjective
{
public:
  CostThresholdObjective(ompl::base::OptimizationObjectivePtr objective, double threshold)
    : OptimizationObjective(objective->getSpaceInformation()), objective_(std::move(objective)), threshold_(threshold)
  {
    description_ = objective_->getDescription();
    setCostThreshold(objective_->getCostThreshold());
    if (objective_->hasCostToGoHeuristic())
    {
      const ompl::base::OptimizationObjective* wrapped = objective_.get();
      setCostToGoHeuristic([wrapped](const ompl::base::State* state, const ompl::base::Goal* goal) {
        return wrapped->costToGo(state, goal);
      });
    }
  }

  bool isSatisfied(ompl::base::Cost c) const override
  {
    return objective_->isSatisfied(c) || meetsCostThreshold(*objective_, threshold_, c);
  }

  bool isCostBetterThan(ompl::base::Cost c1, ompl::base::Cost c2) const override
  {
    return objective_->isCostBetterThan(c1, c2);
  }
  bool isCostEquivalentTo(ompl::base::Cost c1, ompl::base::Cost c2) const override
  {
    return objective_->isCostEquivalentTo(c1, c2);
  }
  bool isFinite(ompl::base::Cost cost) const override { return objective_->isFinite(cost); }
  ompl::base::Cost betterCost(ompl::base::Cost c1, ompl::base::Cost c2) const override
  {
    return objective_->betterCost(c1, c2);
  }
  ompl::base::Cost stateCost(const ompl::base::State* s) const override { return objective_->stateCost(s); }
  ompl::base::Cost motionCost(const ompl::base::State* s1, const ompl::base::State* s2) const override
  {
    return objective_->motionCost(s1, s2);
  }
  ompl::base::Cost controlCost(const ompl::control::Control* c, unsigned int steps) const override
  {
    return objective_->controlCost(c, steps);
  }
  ompl::base::Cost combineCosts(ompl::base::Cost c1, ompl::base::Cost c2) const override
  {
    return objective_->combineCosts(c1, c2);
  }
  ompl::base::Cost subtractCosts(ompl::base::Cost c1, ompl::base::Cost c2) const override
  {
    return objective_->subtractCosts(c1, c2);
  }
  ompl::base::Cost identityCost() const override { return objective_->identityCost(); }
  ompl::base::Cost infiniteCost() const override { return objective_->infiniteCost(); }
  ompl::base::Cost initialCost(const ompl::base::State* s) const override { return objective_->initialCost(s); }
  ompl::base::Cost terminalCost(const ompl::base::State* s) const override { return objective_->terminalCost(s); }
  bool isSymmetric() const override { return objective_->isSymmetric(); }
  ompl::base::Cost averageStateCost(unsigned int num_states) const override
  {
    return objective_->averageStateCost(num_states);
  }
  ompl::base::Cost motionCostHeuristic(const ompl::base::State* s1, const ompl::base::State* s2) const override
  {
    return objective_->motionCostHeuristic(s1, s2);
  }
  ompl::base::Cost motionCostBestEstimate(const ompl::base::State* s1, const ompl::base::State* s2) const override
  {
    return objective_->motionCostBestEstimate(s1, s2);
  }
  ompl::base::InformedSamplerPtr allocInformedStateSampler(const ompl::base::ProblemDefinitionPtr& prob_defn,
                                                           unsigned int max_num_calls) const override
  {
    return objective_->allocInformedStateSampler(prob_defn, max_num_calls);
  }
  void print(std::ostream& out) const override { objective_->print(out); }

private:
  ompl::base::OptimizationObjectivePtr objective_;
  /** @brief OMPLSolverConfig::cost_threshold (objective cost units) */
  double threshold_;
};

/** @brief Sets a problem definition's optimization objective, and restores the previous one on destruction */
class ScopedOptimizationObjective
{
public:
  ScopedOptimizationObjective(ompl::base::ProblemDefinitionPtr pdef,
                              const ompl::base::OptimizationObjectivePtr& objective)
    : pdef_(std::move(pdef)), previous_(pdef_->getOptimizationObjective())
  {
    pdef_->setOptimizationObjective(objective);
  }
  ~ScopedOptimizationObjective() { pdef_->setOptimizationObjective(previous_); }
  ScopedOptimizationObjective(const ScopedOptimizationObjective&) = delete;
  ScopedOptimizationObjective& operator=(const ScopedOptimizationObjective&) = delete;
  ScopedOptimizationObjective(ScopedOptimizationObjective&&) = delete;
  ScopedOptimizationObjective& operator=(ScopedOptimizationObjective&&) = delete;

private:
  ompl::base::ProblemDefinitionPtr pdef_;
  ompl::base::OptimizationObjectivePtr previous_;
};

/** @brief An error message if the cost termination options of the solver config are inconsistent, else empty */
std::string checkCostTermination(const OMPLSolverConfig& solver_config)
{
  if (!solver_config.optimize && (solver_config.cost_threshold.has_value() || solver_config.cost_convergence))
    return ERROR_COST_TERMINATION_REQUIRES_OPTIMIZE;

  if (solver_config.cost_threshold.has_value() && !std::isfinite(*solver_config.cost_threshold))
    return "cost_threshold must be finite";

  if (solver_config.cost_convergence)
  {
    if (solver_config.cost_convergence->solutions_window < 1)
      return "cost_convergence.solutions_window must be at least 1";

    const double epsilon = solver_config.cost_convergence->epsilon;
    if (!std::isfinite(epsilon) || !(epsilon > 0.0))
      return "cost_convergence.epsilon must be positive and finite";
  }

  return {};
}

/**
 * @brief Run every planner on its own thread until one of them finds a solution or @p solve_time (s) elapses.
 *
 * This is ompl::tools::ParallelPlan::solve(solve_time, 1, max_solutions, false) (OMPL 1.7
 * src/ompl/tools/multiplan/src/ParallelPlan.cpp:79-167), with these differences:
 * - Exceptions. ParallelPlan's worker catches ompl::Exception only, logs it and returns, and the other workers keep
 *   planning; any other exception leaves the worker's thread function, so the process calls std::terminate. Here
 *   every worker captures any exception, including ompl::Exception, and stops the other workers. The first captured
 *   exception is rethrown unchanged once all workers have joined, so a planner's ompl::Exception now fails the solve
 *   even when another planner would have found a plan.
 * - A thread that cannot be started stops and joins the workers already running, then propagates.
 * - A planner bound to other space information throws std::runtime_error from parallelPlan (ParallelPlan::addPlanner
 *   threw ompl::Exception).
 * - ParallelPlan's OMPL_INFORM/OMPL_WARN/OMPL_DEBUG lines are not logged.
 *
 * Path hybridization is not offered: it was disabled here before because it returned a trajectory that starts at
 * the end state and finishes at the end state.
 *
 * @param stop_early When set, also ends the solve once it returns true; polled from the planner threads
 * @throws Whatever a planner threw on its worker thread
 */
ompl::base::PlannerStatus solveInParallel(const ompl::base::ProblemDefinitionPtr& pdef,
                                          const std::vector<ompl::base::PlannerPtr>& planners,
                                          double solve_time,
                                          const std::function<bool()>& stop_early = {})
{
  if (!pdef->getSpaceInformation()->isSetup())
    pdef->getSpaceInformation()->setup();

  const ompl::base::PlannerTerminationCondition deadline = ompl::base::timedPlannerTerminationCondition(
      solve_time, std::min(solve_time / DEADLINE_CHECKS_PER_SOLVE, MAX_DEADLINE_CHECK_INTERVAL_S));
  const ompl::base::PlannerTerminationCondition ptc =
      stop_early ?
          ompl::base::PlannerTerminationCondition([deadline, stop_early]() { return deadline() || stop_early(); }) :
          deadline;

  std::mutex error_mutex;
  std::exception_ptr first_error;

  std::vector<std::thread> workers;
  workers.reserve(planners.size());
  const auto join_all = [&workers]() {
    for (auto& worker : workers)
      worker.join();
  };

  for (const auto& planner : planners)
  {
    const auto solve_one = [&planner, &ptc, &error_mutex, &first_error]() {
      try
      {
        // As ParallelPlan with a minimum solution count of 1: the first solution ends every worker
        if (planner->solve(ptc))
          ptc.terminate();
      }
      catch (...)
      {
        {
          const std::lock_guard<std::mutex> lock(error_mutex);
          if (!first_error)
            first_error = std::current_exception();
        }
        ptc.terminate();
      }
    };

    try
    {
      workers.emplace_back(solve_one);
    }
    catch (...)
    {
      // Could not start a thread: stop and join the workers already running before propagating
      ptc.terminate();
      join_all();
      throw;
    }
  }

  join_all();

  if (first_error)
    std::rethrow_exception(first_error);

  return { pdef->hasSolution(), pdef->hasApproximateSolution() };
}

/** @brief What running the planners on one segment produced */
struct SolveOutcome
{
  ompl::base::PlannerStatus status;
  /** @brief The criterion, first solution or missing objective that ended the solve; unset when the budget ran out */
  std::optional<OMPLTerminationReason> reason;
  /** @brief Whether the last solve returned at or after the planning_time deadline */
  bool ran_to_deadline{ false };
};

/** @brief Run the planners once, ending at the first solution or the deadline @p end */
SolveOutcome solveOnce(const ompl::base::ProblemDefinitionPtr& pdef,
                       const std::vector<ompl::base::PlannerPtr>& planners,
                       const OMPLSolverConfig& solver_config,
                       const ompl::time::point& end)
{
  SolveOutcome outcome;
  outcome.status = solveInParallel(pdef, planners, solver_config.planning_time);
  outcome.ran_to_deadline = ompl::time::now() >= end;
  if (outcome.status == ompl::base::PlannerStatus::EXACT_SOLUTION)
    outcome.reason = OMPLTerminationReason::FIRST_SOLUTION;
  return outcome;
}

/**
 * @brief The convergence test of one optimize loop, fed through the problem definition's intermediate-solution callback
 * while this exists. The callback set before is chained, and restored on destruction.
 */
struct ConvergenceTest
{
  ConvergenceTest(const ompl::base::ProblemDefinitionPtr& pdef, const OMPLCostConvergence& config)
    : monitor(config), callback(pdef, monitor)
  {
  }

  CostConvergenceMonitor monitor;
  ScopedConvergenceCallback callback;
};

/** @brief The convergence test @p solver_config asks for, or nullptr */
std::unique_ptr<ConvergenceTest> createConvergenceTest(const ompl::base::ProblemDefinitionPtr& pdef,
                                                       const OMPLSolverConfig& solver_config)
{
  if (!solver_config.cost_convergence)
    return nullptr;
  return std::make_unique<ConvergenceTest>(pdef, *solver_config.cost_convergence);
}

/**
 * @brief Judge the best exact solution after a solve against the criteria, strongest first (see OMPLTerminationReason)
 * @param objective The objective @p cost is priced with
 * @param cost The cost of the best exact solution (objective cost units)
 * @param cost_converged Whether the convergence test holds
 * @param solution_count The number of solutions the problem definition holds
 * @param solve_ran_to_deadline Whether the solve returned at or after the deadline
 * @return The first criterion that holds, if any
 */
std::optional<OMPLTerminationReason> judgeSolution(const OMPLSolverConfig& solver_config,
                                                   const ompl::base::OptimizationObjective& objective,
                                                   ompl::base::Cost cost,
                                                   bool cost_converged,
                                                   std::size_t solution_count,
                                                   bool solve_ran_to_deadline)
{
  if (objective.isSatisfied(cost))
    return OMPLTerminationReason::OBJECTIVE_SATISFIED;

  if (solver_config.cost_threshold.has_value() && meetsCostThreshold(objective, *solver_config.cost_threshold, cost))
    return OMPLTerminationReason::COST_THRESHOLD;

  if (cost_converged)
    return OMPLTerminationReason::COST_CONVERGED;

  // The count ends the loop only between solves: a solve that ran to the deadline was not ended by it. An anytime
  // planner (AIT*, EIT*) files every improvement into the problem definition, so its one solve can hold
  // max_solutions solutions by the time the deadline ends it.
  if (!solve_ran_to_deadline && solution_count >= static_cast<std::size_t>(solver_config.max_solutions))
    return OMPLTerminationReason::MAX_SOLUTIONS;

  return std::nullopt;
}

/**
 * @brief Solve repeatedly until the best solution meets a criterion or the deadline @p end passes.
 *
 * After every solve the best solution is judged by judgeSolution: the first criterion that holds ends the loop and is
 * the reason, whether or not that solve ran to the deadline. Only exact solutions meet a criterion: an approximate
 * solution does not reach the goal, and the best solution is exact whenever one exists
 * (ompl::base::PlannerSolution::operator<).
 *
 * @param profile_objective The profile's objective, which solutions are judged against; may be nullptr
 */
SolveOutcome solveUntilCriterion(const ompl::base::ProblemDefinitionPtr& pdef,
                                 const std::vector<ompl::base::PlannerPtr>& planners,
                                 const OMPLSolverConfig& solver_config,
                                 const ompl::base::OptimizationObjectivePtr& profile_objective,
                                 const ompl::time::point& end)
{
  // While cost_convergence is set, the planners that report intermediate solutions feed the convergence test, and a
  // solve also ends once the test converges
  const std::unique_ptr<ConvergenceTest> convergence = createConvergenceTest(pdef, solver_config);
  std::function<bool()> stop_early;
  if (convergence)
    stop_early = [&monitor = convergence->monitor]() { return monitor.converged(); };

  SolveOutcome outcome;
  while (ompl::time::now() < end)
  {
    if (convergence)
      convergence->monitor.beginSolve();

    const ompl::base::PlannerStatus local_result =
        solveInParallel(pdef, planners, std::max(ompl::time::seconds(end - ompl::time::now()), 0.0), stop_early);
    outcome.ran_to_deadline = ompl::time::now() >= end;
    if (!local_result)
      continue;

    if (outcome.status != ompl::base::PlannerStatus::EXACT_SOLUTION)
      outcome.status = local_result;

    if (!pdef->hasOptimizationObjective())
    {
      outcome.reason = OMPLTerminationReason::NO_OBJECTIVE;
      return outcome;
    }

    if (!pdef->hasExactSolution())
    {
      // Converged ends every later solve at once, so the loop would spin to the deadline without a solution
      if (convergence && convergence->monitor.converged())
        throw std::runtime_error(ERROR_CONVERGED_WITHOUT_EXACT_SOLUTION);
      continue;
    }

    // The profile's objective when there is one; else the one a planner set on the problem definition
    const ompl::base::OptimizationObjectivePtr objective =
        profile_objective ? profile_objective : pdef->getOptimizationObjective();
    const ompl::base::Cost obj_cost = pdef->getSolutionPath()->cost(objective);
    TESSERACT_LOG_DEBUG("Motion Objective Cost: {}", obj_cost.value());

    // A solve whose planners reported no intermediate solution feeds its best cost here
    if (convergence)
      convergence->monitor.processSolveSolution(obj_cost.value());

    outcome.reason = judgeSolution(solver_config,
                                   *objective,
                                   obj_cost,
                                   convergence && convergence->monitor.converged(),
                                   pdef->getSolutionCount(),
                                   outcome.ran_to_deadline);
    if (outcome.reason)
      return outcome;
  }
  return outcome;
}

ParallelPlanResult failure(std::string message, std::optional<SegmentTermination> termination = std::nullopt)
{
  ParallelPlanResult result;
  result.success = false;
  result.message = std::move(message);
  result.termination = termination;
  return result;
}
}  // namespace

std::string toString(OMPLTerminationReason reason)
{
  switch (reason)
  {
    case OMPLTerminationReason::FIRST_SOLUTION:
      return "FIRST_SOLUTION";
    case OMPLTerminationReason::NO_OBJECTIVE:
      return "NO_OBJECTIVE";
    case OMPLTerminationReason::OBJECTIVE_SATISFIED:
      return "OBJECTIVE_SATISFIED";
    case OMPLTerminationReason::COST_THRESHOLD:
      return "COST_THRESHOLD";
    case OMPLTerminationReason::COST_CONVERGED:
      return "COST_CONVERGED";
    case OMPLTerminationReason::MAX_SOLUTIONS:
      return "MAX_SOLUTIONS";
    case OMPLTerminationReason::TIME_LIMIT:
      return "TIME_LIMIT";
  }
  throw std::invalid_argument("toString: invalid OMPLTerminationReason value " +
                              std::to_string(static_cast<int>(reason)));
}

OMPLTerminationReason terminationReasonFromString(const std::string& token)
{
  for (const OMPLTerminationReason reason : ALL_TERMINATION_REASONS)
  {
    if (toString(reason) == token)
      return reason;
  }
  throw std::invalid_argument("terminationReasonFromString: '" + token + "' names no OMPLTerminationReason");
}

namespace
{
ParallelPlanResult parallelPlan(ompl::geometric::SimpleSetup& simple_setup,
                                const OMPLSolverConfig& solver_config,
                                const unsigned num_output_states)
{
  if (std::string config_error = checkCostTermination(solver_config); !config_error.empty())
    return failure(std::string(ERROR_INVALID_INPUT) + config_error);

  simple_setup.setup();
  const ompl::base::ProblemDefinitionPtr& pdef = simple_setup.getProblemDefinition();

  // The profile's objective. While cost_threshold is set, the planners see it wrapped in a CostThresholdObjective
  // for this call only, so an optimizing planner can end its own solve at the threshold; the reasons below are
  // judged against the profile's objective.
  const ompl::base::OptimizationObjectivePtr profile_objective = pdef->getOptimizationObjective();
  std::optional<ScopedOptimizationObjective> threshold_objective;
  if (solver_config.optimize && solver_config.cost_threshold.has_value() && profile_objective)
    threshold_objective.emplace(
        pdef, std::make_shared<CostThresholdObjective>(profile_objective, *solver_config.cost_threshold));

  std::vector<ompl::base::PlannerPtr> planners;
  planners.reserve(solver_config.planners.size());
  for (const auto& configurator : solver_config.planners)
  {
    ompl::base::PlannerPtr planner = configurator->create(simple_setup.getSpaceInformation());
    // Refuse a planner that would skip this SpaceInformation's motion validator (EIT* under continuous collision)
    checkPlannerHonoursMotionValidator(*planner);
    if (planner->getSpaceInformation().get() != pdef->getSpaceInformation().get())
      throw std::runtime_error("OMPLMotionPlanner: planner instance does not match the space information");
    if (planner->getProblemDefinition().get() != pdef.get())
      planner->setProblemDefinition(pdef);
    planners.push_back(std::move(planner));
  }

  const ompl::time::point end = ompl::time::now() + ompl::time::seconds(solver_config.planning_time);
  // Solve problem. Results are stored in the response
  const SolveOutcome outcome = solver_config.optimize ?
                                   solveUntilCriterion(pdef, planners, solver_config, profile_objective, end) :
                                   solveOnce(pdef, planners, solver_config, end);

  // deadline_reached, as OMPLMotionPlanner::solve defines it: the budget had run out when the solve ended, because the
  // last solve ran to the deadline or the work after it (pricing the solution) used up the rest
  std::optional<SegmentTermination> termination;
  if (outcome.reason)
    termination = SegmentTermination::ended(*outcome.reason, outcome.ran_to_deadline || ompl::time::now() >= end);
  else if (solver_config.optimize)
    // The optimize loop ran out of budget without the best solution meeting any criterion, or without an exact one
    termination = SegmentTermination::timeLimit();

  if (termination)
    TESSERACT_LOG_DEBUG("OMPL solve ended: {}", termination->token());

  if (outcome.status != ompl::base::PlannerStatus::EXACT_SOLUTION)
  {
    std::string message(ERROR_FAILED_TO_FIND_VALID_SOLUTION);
    if (termination)
      message += std::string(TERMINATION_PREFIX) + termination->token();
    return failure(std::move(message), termination);
  }

  if (!termination)
    throw std::logic_error("OMPLMotionPlanner: an exact solution was found without a termination reason");

  if (solver_config.simplify)
  {
    // A positive simplify_time bounds the simplification routine; OMPL treats <= 0 (the default) as the
    // unbounded simplifyMax which runs every simplification step to completion.
    simple_setup.simplifySolution(solver_config.simplify_time);
  }

  // Interpolate the path if there are currently fewer states than requested
  if (simple_setup.getSolutionPath().getStateCount() < num_output_states)
    simple_setup.getSolutionPath().interpolate(num_output_states);

  ParallelPlanResult result;
  result.success = true;
  result.message = "SUCCESS";
  result.termination = termination;
  return result;
}
}  // namespace

long OMPLMotionPlanner::assignTrajectory(tesseract::command_language::CompositeInstruction& output,
                                         boost::uuids::uuid start_uuid,
                                         boost::uuids::uuid end_uuid,
                                         long start_index,
                                         const std::vector<tesseract::common::JointId>& joint_ids,
                                         const tesseract::common::TrajArray& traj,
                                         const bool format_result_as_input)
{
  bool found{ false };
  Eigen::Index row{ 0 };
  auto& ci = output.getInstructions();
  for (auto it = ci.begin() + start_index; it != ci.end(); ++it)
  {
    if (it->isMoveInstruction())
    {
      auto& mi = it->as<tesseract::command_language::MoveInstructionPoly>();
      if (mi.getUUID() == start_uuid)
        found = true;

      if (mi.getUUID() == end_uuid)
      {
        std::vector<tesseract::command_language::InstructionPoly> extra;
        for (; row < traj.rows() - 1; ++row)
        {
          tesseract::command_language::MoveInstructionPoly child = mi.createChild();
          if (format_result_as_input)
          {
            tesseract::command_language::JointWaypointPoly jwp = mi.createJointWaypoint();
            jwp.setIsConstrained(false);
            jwp.setJointIds(joint_ids);
            jwp.setPosition(traj.row(row));
            child.getWaypoint() = jwp;
          }
          else
          {
            tesseract::command_language::StateWaypointPoly swp = mi.createStateWaypoint();
            swp.setJointIds(joint_ids);
            swp.setPosition(traj.row(row));
            child.getWaypoint() = swp;
          }

          extra.emplace_back(child);
        }

        assignSolution(mi, joint_ids, traj.row(row), format_result_as_input);

        if (!extra.empty())
          ci.insert(it, extra.begin(), extra.end());

        start_index += static_cast<long>(extra.size());
        break;
      }

      if (found)
        assignSolution(mi, joint_ids, traj.row(row++), format_result_as_input);
    }

    ++start_index;
  }

  return start_index;
}

PlannerResponse OMPLMotionPlanner::solve(const PlannerRequest& request) const
{
  if (request.verbose)
    ompl::msg::setLogLevel(ompl::msg::LOG_DEBUG);
  else
    ompl::msg::setLogLevel(ompl::msg::LOG_ERROR);

  PlannerResponse response;
  response.results = request.instructions;

  std::string reason;
  if (!checkRequest(request, reason))
  {
    response.successful = false;
    response.message = std::string(ERROR_INVALID_INPUT) + reason;
    return response;
  }

  // Assume all the plan instructions have the same manipulator as the composite
  tesseract::common::ManipulatorInfo composite_mi = request.instructions.getManipulatorInfo();
  assert(!composite_mi.empty());

  // Flatten the input for planning
  auto move_instructions = request.instructions.flatten(&tesseract::command_language::moveFilter);

  // This is for replanning the same problem
  CachedSimpleSetups cached_simple_setups;
  if (request.data != nullptr)
    cached_simple_setups = *std::static_pointer_cast<CachedSimpleSetups>(request.data);
  else
    cached_simple_setups.reserve(move_instructions.size());

  // Transform plan instructions into ompl problem
  unsigned num_output_states = 1;
  long start_index{ 0 };
  std::size_t segment{ 1 };
  std::vector<std::string> termination_tokens;  // one per planned segment, in program order
  std::reference_wrapper<const tesseract::command_language::InstructionPoly> start_instruction =
      move_instructions.front();
  for (std::size_t i = 1; i < move_instructions.size(); ++i)
  {
    ++num_output_states;

    std::reference_wrapper<const tesseract::command_language::InstructionPoly> end_instruction = move_instructions[i];
    const auto& end_move_instruction = end_instruction.get().as<tesseract::command_language::MoveInstructionPoly>();
    const auto& waypoint = end_move_instruction.getWaypoint();
    if (waypoint.isJointWaypoint() && !waypoint.as<tesseract::command_language::JointWaypointPoly>().isConstrained())
      continue;

    // Get Plan Profile
    auto cur_move_profile = request.profiles->getProfile<OMPLMoveProfile>(
        name_, end_move_instruction.getProfile(name_), std::make_shared<OMPLRealVectorMoveProfile>());

    if (!cur_move_profile)
      throw std::runtime_error("OMPLMotionPlanner: Invalid profile");

    // Get end state kinematics data
    tesseract::common::ManipulatorInfo end_mi = composite_mi.getCombined(end_move_instruction.getManipulatorInfo());
    tesseract::kinematics::JointGroup::ConstPtr manip = request.env->getJointGroup(end_mi.manipulator);

    // Create problem data
    const auto& start_move_instruction = start_instruction.get().as<tesseract::command_language::MoveInstructionPoly>();
    std::unique_ptr<OMPLSolverConfig> solver_config = cur_move_profile->createSolverConfig();
    OMPLStateExtractor extractor = cur_move_profile->createStateExtractor(*manip);
    std::shared_ptr<ompl::geometric::SimpleSetup> simple_setup;

    if (cached_simple_setups.empty() || segment > cached_simple_setups.size())
    {
      simple_setup =
          cur_move_profile->createSimpleSetup(start_move_instruction, end_move_instruction, composite_mi, request.env);
      cached_simple_setups.push_back(simple_setup);
    }
    else
    {
      simple_setup = cached_simple_setups.at(segment - 1);
    }

    // Parallel Plan problem
    const ParallelPlanResult status = parallelPlan(*simple_setup, *solver_config, num_output_states);
    if (!status.success)
    {
      response.successful = false;
      response.message = status.message;
      response.data = std::make_shared<CachedSimpleSetups>(cached_simple_setups);
      return response;
    }
    termination_tokens.push_back(status.termination.value().token());

    // Extract Solution
    const std::vector<tesseract::common::JointId>& joint_ids = manip->getJointIds();
    const Eigen::MatrixX2d joint_limits = manip->getLimits().joint_limits;
    tesseract::common::TrajArray traj = toTrajArray(simple_setup->getSolutionPath(), extractor);
    assert(checkStartState(simple_setup->getProblemDefinition(), traj.row(0), extractor));
    assert(checkGoalState(simple_setup->getProblemDefinition(), traj.bottomRows(1).transpose(), extractor));
    assert(traj.rows() >= num_output_states);

    // Enforce limits
    for (Eigen::Index i = 0; i < traj.rows(); i++)
    {
      assert(tesseract::common::satisfiesLimits<double>(traj.row(i), joint_limits, 1e-4));
      tesseract::common::enforceLimits<double>(traj.row(i), joint_limits);
    }

    // Assign trajectory to results
    start_index = assignTrajectory(response.results,
                                   start_move_instruction.getUUID(),
                                   end_move_instruction.getUUID(),
                                   start_index,
                                   joint_ids,
                                   traj,
                                   request.format_result_as_input);

    // Reset data for next segment
    start_instruction = end_instruction;
    num_output_states = 1;
    ++segment;
  }

  response.successful = true;
  response.message = SOLUTION_FOUND;
  if (!termination_tokens.empty())
  {
    response.message += " (" + std::string(TERMINATION_PREFIX) + termination_tokens.front();
    for (auto it = std::next(termination_tokens.begin()); it != termination_tokens.end(); ++it)
      response.message += ", " + *it;
    response.message += ")";
  }
  response.data = std::make_shared<CachedSimpleSetups>(cached_simple_setups);
  return response;
}

void OMPLMotionPlanner::clear() {}

std::unique_ptr<MotionPlanner> OMPLMotionPlanner::clone() const { return std::make_unique<OMPLMotionPlanner>(name_); }

}  // namespace tesseract::motion_planners
