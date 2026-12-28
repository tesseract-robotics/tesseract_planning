/**
 * @file ompl_termination_tests.cpp
 * @brief Unit tests for why the OMPL planner's solve ends: termination reasons, cost threshold, cost convergence,
 * and exceptions thrown on planner threads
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
#include <ompl/base/goals/GoalSampleableRegion.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/objectives/StateCostIntegralObjective.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/informedtrees/EITstar.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/util/Exception.h>
#include <ompl/util/RandomNumbers.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>
#include <thread>
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/serialization.h>
#include <tesseract/common/unit_test_utils.h>

#include <tesseract/environment/environment.h>
#include <tesseract/environment/commands/add_link_command.h>
#include <tesseract/geometry/impl/box.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract/scene_graph/joint.h>

#include <tesseract/motion_planners/ompl/ompl_motion_planner.h>
#include <tesseract/motion_planners/ompl/ompl_planner_configurator.h>
#include <tesseract/motion_planners/ompl/ompl_solver_config.h>
#include <tesseract/motion_planners/ompl/cereal_serialization.h>
#include <tesseract/motion_planners/ompl/profile/ompl_real_vector_move_profile.h>
#include <tesseract/motion_planners/simple/interpolation.h>
#include <tesseract/motion_planners/types.h>

#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/utils.h>

using namespace tesseract::scene_graph;
using namespace tesseract::environment;
using namespace tesseract::motion_planners;
using namespace tesseract::command_language;

namespace
{
/** @brief ompl::RNG seed set in main(); every planner and sampler RNG draws its own seed from it */
constexpr int SEED = 1;

const std::string OMPL_DEFAULT_NAMESPACE = "OMPLMotionPlannerTask";
const std::string PROFILE_NAME = "TEST_PROFILE";

/** @brief Start and goal joint states (rad) of the lbr_iiwa_14_r820; they differ by 1 rad in the first joint */
const std::vector<double> START_STATE = { -0.5, 0.5, 0.0, -1.3348, 0.0, 1.4959, 0.0 };
const std::vector<double> END_STATE = { 0.5, 0.5, 0.0, -1.3348, 0.0, 1.4959, 0.0 };

/** @brief Seed program interpolation, as in ompl_planner_tests.cpp: at most 3.14 rad per joint-space step */
constexpr double SEED_STATE_SEGMENT_LENGTH_RAD = 3.14;
/** @brief Seed program interpolation, as in ompl_planner_tests.cpp: at most 1 m per Cartesian step */
constexpr double SEED_TRANSLATION_SEGMENT_LENGTH_M = 1.0;
/** @brief Seed program interpolation, as in ompl_planner_tests.cpp: at most 3.14 rad per Cartesian rotation step */
constexpr double SEED_ROTATION_SEGMENT_LENGTH_RAD = 3.14;
/** @brief Seed program interpolation: at least 10 steps per segment, so a segment plans to 11 states */
constexpr int SEED_STEPS_PER_SEGMENT = 10;

/**
 * @brief A planning time (s) the deadline cannot be the reason for. The default solve of this problem takes 0.08 s
 * (macOS arm64, release) and took 38 s in the worst run seen (debug with coverage, emulated, overloaded cores)
 */
constexpr double GENEROUS_PLANNING_TIME_S = 300.0;

/** @brief OMPLSolverConfig's shipped planning time (s) */
constexpr double DEFAULT_PLANNING_TIME_S = 5.0;
/** @brief OMPLSolverConfig's shipped max_solutions */
constexpr int DEFAULT_MAX_SOLUTIONS = 10;

/**
 * @brief A planning time (s) the optimize loop runs out: with max_solutions unreachable and no cost termination, only
 * the deadline can end it. A test that needs a solution when it ends uses a planner that finds its first one whatever
 * the deadline (SolvesDespiteDeadlinePlanner), so that the result does not depend on the speed of the machine.
 */
constexpr double SHORT_PLANNING_TIME_S = 1.0;

/** @brief No solve of this problem collects this many solutions within GENEROUS_PLANNING_TIME_S */
constexpr int UNREACHABLE_MAX_SOLUTIONS = std::numeric_limits<int>::max();

/*
 * The anytime-planner tests converge on the second improvement EIT* or AIT* reports, whatever the two costs are. How
 * many improvements a run reports depends on its first path: one that starts near the optimum may report no fifth
 * improvement within 30 s. OMPL's default OMPLCostConvergence (window 10) therefore cannot be the
 * test of the in-solve feed here.
 */
/** @brief Convergence window for the anytime-planner tests: the fewest reports OMPL's rule can converge on */
constexpr std::size_t ANYTIME_SOLUTIONS_WINDOW = 2;
/**
 * @brief Convergence epsilon for the anytime-planner tests (dimensionless fraction): each report is an improvement, so
 * the second moves the average down by less than half, and 1.0 accepts every move between 0 and twice the average
 */
constexpr double ANYTIME_EPSILON = 1.0;

/** @brief The OMPLCostConvergence of the anytime-planner tests */
OMPLCostConvergence anytimeConvergence()
{
  OMPLCostConvergence convergence;
  convergence.solutions_window = ANYTIME_SOLUTIONS_WINDOW;
  convergence.epsilon = ANYTIME_EPSILON;
  return convergence;
}

/**
 * @brief A max_solutions every successful EIT* solve reaches: it files each improvement into the problem definition,
 * the first one included, so the count does not depend on the speed of the machine or the plan
 */
constexpr int ANYTIME_REACHABLE_MAX_SOLUTIONS = 1;

/**
 * @brief A path length (rad, joint space) every RRTConnect solution of this problem beats. The straight line from
 * START_STATE to END_STATE is 1 rad long; the first RRTConnect solution at SEED is 5.63 rad
 * (FirstSolutionWhenNotOptimizing, macOS arm64). That test measures the response, which is the raw solution path
 * the threshold prices, interpolated: simplify is off by default, and linear interpolation keeps a joint-space
 * polyline's length. 100 rad is ~18x that, so the first solution meets the threshold.
 */
constexpr double PATH_LENGTH_THRESHOLD_RAD = 100.0;

/**
 * @brief A path length (rad, joint space) no solution of this problem reaches: START_STATE and END_STATE differ by
 * 1 rad in one joint, so every path is at least 1 rad long, and 0.5 rad is half that lower bound
 */
constexpr double UNREACHABLE_PATH_LENGTH_THRESHOLD_RAD = 0.5;

/**
 * @brief For MaximizePathLengthObjective: a path length (rad) every solution reaches, the 1 rad straight-line lower
 * bound on every path of this problem
 */
constexpr double MAXIMIZING_REACHABLE_THRESHOLD_RAD = 1.0;

/**
 * @brief For MaximizePathLengthObjective: a path length (rad) no solution reaches within SHORT_PLANNING_TIME_S. The
 * joint-limit box of the lbr_iiwa_14_r820 has a diagonal below 17 rad, so a path this long needs more than 58000
 * maximal segments, while the first RRTConnect solution is 5.63 rad.
 */
constexpr double MAXIMIZING_UNREACHABLE_THRESHOLD_RAD = 1.0e6;

/**
 * @brief Per-joint tolerance (rad) when comparing against a default-config reference. It absorbs rounding
 * differences between builds of the same plan (floating-point contraction, libm): the states are O(1) rad, where
 * one ULP is 2.2e-16 rad, so 1e-12 rad allows ~4500 ULP. A different plan differs by orders of magnitude more:
 * consecutive reference states differ by at least 0.019 rad in their largest joint step.
 */
constexpr double REFERENCE_TOLERANCE_RAD = 1e-12;

using JointStates = std::vector<std::array<double, 7>>;

/**
 * @brief How to record a default-config reference for a standard library that has none, printed when
 * DefaultsUnchanged runs there
 */
constexpr const char* RECORD_REFERENCE_INSTRUCTIONS = "Record one: check out tesseract_planning "
                                                      "a6483823830c8cf145370bc79f1ac260cac1f807 (master before the "
                                                      "termination-reason change), add a copy of DefaultsUnchanged "
                                                      "that prints every joint state of the response with "
                                                      "printf(\"%.17g\") instead of comparing (master has no "
                                                      "cost_threshold, cost_convergence or termination token, so "
                                                      "drop those checks), build it Release against OMPL 1.7 with this "
                                                      "standard library, and run it three times as the "
                                                      "only test of a fresh process after ompl::RNG::setSeed(SEED). "
                                                      "The three runs must print identical states. Add them "
                                                      "under this standard library's #if branch of "
                                                      "DEFAULT_CONFIG_REFERENCE, with the toolchain, OMPL version and "
                                                      "image "
                                                      "or machine in its comment.";

/*
 * Joint states (rad) of the default-config plan of this problem, recorded before the termination-reason change: the
 * references for DefaultsUnchanged, one per standard library. OMPL hands every RNG its seed from a process-wide
 * generator through std::uniform_int_distribution (OMPL 1.7 RandomNumbers.cpp:113) and samples through
 * std::uniform_real_distribution and std::normal_distribution. The standard fixes the engines but not the
 * distribution algorithms, so each standard library plans a different (equally valid) path on the same seed and needs
 * its own recording. A standard library without one fails DefaultsUnchanged with RECORD_REFERENCE_INSTRUCTIONS, except
 * where SEED_REACHES_PLANNER is false and no recording is possible.
 */
#if defined(_LIBCPP_VERSION)
constexpr auto STANDARD_LIBRARY{ "libc++" };
/**
 * @brief libc++ reference. How it was generated: tesseract_planning origin/master
 * a6483823830c8cf145370bc79f1ac260cac1f807, a master-compatible copy of DefaultsUnchanged that printed every state
 * with printf("%.17g"), run three times as the only test of a fresh process after ompl::RNG::setSeed(SEED); all
 * three runs printed identical states. Built Release with the conda-forge clang 19 toolchain against OMPL 1.7.0 on
 * macOS arm64.
 */
const std::optional<JointStates> DEFAULT_CONFIG_REFERENCE = JointStates{
  { -0.5, 0.5, 0, -1.3348, 0, 1.4959, 0 },
  { -0.38099763764849987,
    0.24258319069855705,
    -0.23109175831836867,
    -1.1145128216421754,
    -0.20125500969615834,
    1.5570672306469056,
    0.29376487499271775 },
  { -0.26199527529699973,
    -0.014833618602885885,
    -0.46218351663673735,
    -0.89422564328435061,
    -0.40251001939231668,
    1.6182344612938113,
    0.5875297499854355 },
  { -0.14299291294549965,
    -0.27225042790432874,
    -0.69327527495510599,
    -0.67393846492652598,
    -0.60376502908847496,
    1.6794016919407169,
    0.88129462497815325 },
  { -0.023990550593999477,
    -0.5296672372057718,
    -0.92436703327347469,
    -0.45365128656870124,
    -0.80502003878463335,
    1.7405689225876226,
    1.175059499970871 },
  { 0.095011811757500633,
    -0.78708404650721453,
    -1.1554587915918433,
    -0.23336410821087672,
    -1.0062750484807916,
    1.8017361532345282,
    1.4688243749635888 },
  { 0.10277897059783458,
    -0.80388537050203246,
    -1.1705419072383136,
    -0.21898619611749862,
    -1.0194107509730312,
    1.8057284739487554,
    1.4879980989190824 },
  { 0.20208422794837594,
    -0.47791402787652437,
    -0.87790643042873517,
    -0.49793964708812399,
    -0.76455806322977349,
    1.7282713554615665,
    1.1159985741893119 },
  { 0.30138948529891729,
    -0.15194268525101629,
    -0.58527095361915682,
    -0.77689309805874929,
    -0.50970537548651562,
    1.6508142369743777,
    0.74399904945954121 },
  { 0.40069474264945865,
    0.1740286573744918,
    -0.29263547680957841,
    -1.0558465490293747,
    -0.25485268774325781,
    1.5733571184871888,
    0.3719995247297706 },
  { 0.5, 0.5, 0, -1.3348, 0, 1.4959, 0 },
};
#elif defined(__GLIBCXX__)
constexpr auto STANDARD_LIBRARY{ "libstdc++" };
/**
 * @brief libstdc++ reference. How it was generated: the commit before the termination-reason change, with a copy of
 * DefaultsUnchanged that printed every state with printf("%.17g"), run three times as the only test of a fresh process
 * after ompl::RNG::setSeed(SEED); all three runs printed identical states. The same recorder reproduces the libc++
 * reference on macOS arm64. Built Release with g++ 11.4.0 against ros-humble-ompl 1.7.0 on Ubuntu jammy x86_64
 * (ghcr.io/tesseract-robotics/trajopt:jammy-master).
 */
const std::optional<JointStates> DEFAULT_CONFIG_REFERENCE = JointStates{
  { -0.5, 0.5, 0, -1.3348, 0, 1.4959, 0 },
  { -0.79959628815884165,
    0.50430983770603,
    0.12002801307778557,
    -1.1229754802908838,
    -0.36529237310625479,
    1.1232743038745838,
    0.25992548082949229 },
  { -1.0991925763176833,
    0.5086196754120601,
    0.24005602615557114,
    -0.91115096058176759,
    -0.73058474621250957,
    0.75064860774916753,
    0.51985096165898459 },
  { -1.3987888644765247,
    0.51292951311809021,
    0.36008403923335675,
    -0.6993264408726515,
    -1.0958771193187644,
    0.37802291162375123,
    0.77977644248847688 },
  { -1.6983851526353664,
    0.5172393508241202,
    0.48011205231114229,
    -0.4875019211635353,
    -1.4611694924250191,
    0.0053972154983350507,
    1.0397019233179692 },
  { -0.95408914309578752,
    0.42420166001792964,
    -0.023702180066986323,
    -0.58467517371432942,
    -1.3936003069385212,
    -0.066457322233007293,
    1.1508767771526929 },
  { -0.20979313355620866,
    0.33116396921173907,
    -0.52751641244511494,
    -0.68184842626512365,
    -1.3260311214520231,
    -0.13831185996434964,
    1.2620516309874166 },
  { 0.53450287598337021,
    0.23812627840554845,
    -1.0313306448232438,
    -0.77902167881591777,
    -1.2584619359655251,
    -0.21016639769569201,
    1.3732264848221403 },
  { 0.52300191732224677,
    0.3254175189370323,
    -0.68755376321549588,
    -0.96428111921061177,
    -0.83897462397701683,
    0.35852240153620529,
    0.91548432321476025 },
  { 0.51150095866112344,
    0.41270875946851615,
    -0.343776881607748,
    -1.1495405596053059,
    -0.41948731198850842,
    0.92721120076810259,
    0.45774216160738013 },
  { 0.5, 0.5, 0, -1.3348, 0, 1.4959, 0 },
};
#elif defined(_MSC_VER) && defined(_CPPLIB_VER)
constexpr auto STANDARD_LIBRARY{ "MSVC STL" };
/** @brief No reference: see SEED_REACHES_PLANNER */
const std::optional<JointStates> DEFAULT_CONFIG_REFERENCE = std::nullopt;
#else
constexpr auto STANDARD_LIBRARY{ "an unrecognized standard library" };
/** @brief No reference: the standard library is not one of libc++, libstdc++ and the MSVC STL */
const std::optional<JointStates> DEFAULT_CONFIG_REFERENCE = std::nullopt;
#endif

/**
 * @brief Whether ompl::RNG::setSeed in this executable seeds the planners, so that a plan is repeatable.
 *
 * Not with MSVC: OMPL exports no symbols for a DLL there, so it is a static library, and this executable and the
 * planner library each hold their own copy of OMPL's seed generator. setSeed reaches only the executable's copy. Three
 * recordings (MSVC 19.44, vcpkg OMPL 1.7.0, each a fresh process) gave three different plans.
 */
#if defined(_MSC_VER)
constexpr bool SEED_REACHES_PLANNER{ false };
#else
constexpr bool SEED_REACHES_PLANNER{ true };
#endif

/** @brief The error ThrowingStateCostObjective throws, distinct from every type the planner throws itself */
class StateCostTestError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/** @brief An objective whose state cost always throws, as a user-supplied objective might on a planner thread */
class ThrowingStateCostObjective : public ompl::base::StateCostIntegralObjective
{
public:
  using ompl::base::StateCostIntegralObjective::StateCostIntegralObjective;

  ompl::base::Cost stateCost(const ompl::base::State* /*s*/) const override
  {
    throw StateCostTestError("state cost failed on a planner thread");
  }
};

/** @brief Path length with an objective-side cost threshold (OptimizationObjective::setCostThreshold) */
class ThresholdPathLengthProfile : public OMPLRealVectorMoveProfile
{
public:
  std::unique_ptr<ompl::base::OptimizationObjective>
  createOptimizationObjective(const ompl::geometric::SimpleSetup& simple_setup,
                              const std::shared_ptr<const Environment>& /*env*/,
                              const std::shared_ptr<const tesseract::kinematics::JointGroup>& /*manip*/,
                              const OMPLStateExtractor& /*state_extractor*/) const override
  {
    auto objective = std::make_unique<ompl::base::PathLengthOptimizationObjective>(simple_setup.getSpaceInformation());
    objective->setCostThreshold(ompl::base::Cost(PATH_LENGTH_THRESHOLD_RAD));
    return objective;
  }
};

/** @brief Optimizes without an objective */
class NoObjectiveProfile : public OMPLRealVectorMoveProfile
{
public:
  std::unique_ptr<ompl::base::OptimizationObjective>
  createOptimizationObjective(const ompl::geometric::SimpleSetup& /*simple_setup*/,
                              const std::shared_ptr<const Environment>& /*env*/,
                              const std::shared_ptr<const tesseract::kinematics::JointGroup>& /*manip*/,
                              const OMPLStateExtractor& /*state_extractor*/) const override
  {
    return nullptr;
  }
};

/** @brief Optimizes ThrowingStateCostObjective */
class ThrowingObjectiveProfile : public OMPLRealVectorMoveProfile
{
public:
  std::unique_ptr<ompl::base::OptimizationObjective>
  createOptimizationObjective(const ompl::geometric::SimpleSetup& simple_setup,
                              const std::shared_ptr<const Environment>& /*env*/,
                              const std::shared_ptr<const tesseract::kinematics::JointGroup>& /*manip*/,
                              const OMPLStateExtractor& /*state_extractor*/) const override
  {
    return std::make_unique<ThrowingStateCostObjective>(simple_setup.getSpaceInformation());
  }
};

/**
 * @brief Path length as a maximizing objective: a longer path is better. It is never satisfied on its own, so only
 * OMPLSolverConfig::cost_threshold can end the optimize loop on cost.
 */
class MaximizePathLengthObjective : public ompl::base::PathLengthOptimizationObjective
{
public:
  using ompl::base::PathLengthOptimizationObjective::PathLengthOptimizationObjective;

  bool isSatisfied(ompl::base::Cost /*c*/) const override { return false; }
  bool isCostBetterThan(ompl::base::Cost c1, ompl::base::Cost c2) const override { return c1.value() > c2.value(); }
  ompl::base::Cost infiniteCost() const override { return ompl::base::Cost(-std::numeric_limits<double>::infinity()); }
};

/** @brief Optimizes MaximizePathLengthObjective */
class MaximizePathLengthProfile : public OMPLRealVectorMoveProfile
{
public:
  std::unique_ptr<ompl::base::OptimizationObjective>
  createOptimizationObjective(const ompl::geometric::SimpleSetup& simple_setup,
                              const std::shared_ptr<const Environment>& /*env*/,
                              const std::shared_ptr<const tesseract::kinematics::JointGroup>& /*manip*/,
                              const OMPLStateExtractor& /*state_extractor*/) const override
  {
    return std::make_unique<MaximizePathLengthObjective>(simple_setup.getSpaceInformation());
  }
};

/**
 * @brief RRTConnect that finds its first exact solution whatever the deadline, and observes it from then on. A test of
 * a solve that ends at the deadline with a solution in hand then holds on a machine of any speed.
 */
class SolvesDespiteDeadlinePlanner : public ompl::geometric::RRTConnect
{
public:
  using ompl::geometric::RRTConnect::RRTConnect;

  ompl::base::PlannerStatus solve(const ompl::base::PlannerTerminationCondition& ptc) override
  {
    if (pdef_->hasExactSolution())
      return ompl::geometric::RRTConnect::solve(ptc);
    return ompl::geometric::RRTConnect::solve(ompl::base::exactSolnPlannerTerminationCondition(pdef_));
  }
};

/** @brief Creates SolvesDespiteDeadlinePlanner */
struct SolvesDespiteDeadlineConfigurator : public OMPLPlannerConfigurator
{
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override
  {
    return std::make_shared<SolvesDespiteDeadlinePlanner>(std::move(si));
  }
  OMPLPlannerType getType() const override { return OMPLPlannerType::RRTConnect; }
};

/**
 * @brief EIT* that finds its first exact solution whatever the deadline, then improves it until the deadline, all in
 * one solve
 */
class SolvesDespiteDeadlineEITstar : public ompl::geometric::EITstar
{
public:
  explicit SolvesDespiteDeadlineEITstar(const ompl::base::SpaceInformationPtr& si) : EITstar(si) {}

  ompl::base::PlannerStatus solve(const ompl::base::PlannerTerminationCondition& ptc) override
  {
    if (!pdef_->hasExactSolution())
      ompl::geometric::EITstar::solve(ompl::base::exactSolnPlannerTerminationCondition(pdef_));
    return ompl::geometric::EITstar::solve(ptc);
  }
};

/** @brief Creates SolvesDespiteDeadlineEITstar */
struct SolvesDespiteDeadlineEITstarConfigurator : public OMPLPlannerConfigurator
{
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override
  {
    return std::make_shared<SolvesDespiteDeadlineEITstar>(si);
  }
  OMPLPlannerType getType() const override { return OMPLPlannerType::EITstar; }
};

/** @brief How often (ms) RunsToDeadlinePlanner polls the termination condition once it holds a solution */
constexpr int DEADLINE_POLL_INTERVAL_MS = 1;

/**
 * @brief RRTConnect that keeps its solve running until the termination condition fires, as a planner does that
 * neither checks the objective nor stops at its first solution
 */
class RunsToDeadlinePlanner : public SolvesDespiteDeadlinePlanner
{
public:
  using SolvesDespiteDeadlinePlanner::SolvesDespiteDeadlinePlanner;

  ompl::base::PlannerStatus solve(const ompl::base::PlannerTerminationCondition& ptc) override
  {
    const ompl::base::PlannerStatus status = SolvesDespiteDeadlinePlanner::solve(ptc);
    while (!ptc)
      std::this_thread::sleep_for(std::chrono::milliseconds(DEADLINE_POLL_INTERVAL_MS));
    return status;
  }
};

/** @brief Creates RunsToDeadlinePlanner */
struct RunsToDeadlineConfigurator : public OMPLPlannerConfigurator
{
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override
  {
    return std::make_shared<RunsToDeadlinePlanner>(std::move(si));
  }
  OMPLPlannerType getType() const override { return OMPLPlannerType::RRTConnect; }
};

/** @brief A planner whose solve throws ompl::Exception, as a planner does on a setup or validity error */
class OmplExceptionPlanner : public ompl::base::Planner
{
public:
  explicit OmplExceptionPlanner(const ompl::base::SpaceInformationPtr& si) : Planner(si, "OmplExceptionPlanner") {}

  ompl::base::PlannerStatus solve(const ompl::base::PlannerTerminationCondition& /*ptc*/) override
  {
    throw ompl::Exception("OmplExceptionPlanner", "solve failed on a planner thread");
  }
};

/** @brief Creates OmplExceptionPlanner; the type is unused by planning */
struct OmplExceptionConfigurator : public OMPLPlannerConfigurator
{
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override
  {
    return std::make_shared<OmplExceptionPlanner>(si);
  }
  OMPLPlannerType getType() const override { return OMPLPlannerType::RRTConnect; }
};

/**
 * @brief A planner that returns the straight path from the start state to the goal at once, as a first-solution
 * planner does, and reports it through the problem definition's intermediate-solution callback @p reports times per
 * solve, as an anytime planner reports each improvement.
 *
 * Every solution costs the same, so OMPLCostConvergence converges on exactly its solutions_window-th feed: the number
 * of solutions held when the solve ends tells how many feeds the solves made. With @p wait_for_deadline, each solve
 * first waits until its termination condition fires, then reports and returns.
 */
class StraightPathPlanner : public ompl::base::Planner
{
public:
  StraightPathPlanner(const ompl::base::SpaceInformationPtr& si, std::size_t reports, bool wait_for_deadline)
    : Planner(si, "StraightPathPlanner"), reports_(reports), wait_for_deadline_(wait_for_deadline)
  {
  }

  ompl::base::PlannerStatus solve(const ompl::base::PlannerTerminationCondition& ptc) override
  {
    while (wait_for_deadline_ && !ptc)
      std::this_thread::sleep_for(std::chrono::milliseconds(DEADLINE_POLL_INTERVAL_MS));

    ompl::base::State* goal_state = si_->allocState();
    pdef_->getGoal()->as<ompl::base::GoalSampleableRegion>()->sampleGoal(goal_state);
    auto path = std::make_shared<ompl::geometric::PathGeometric>(si_, pdef_->getStartState(0), goal_state);
    si_->freeState(goal_state);

    pdef_->addSolutionPath(path, false, 0.0, getName());
    // The path is priced only to report it: with no reports the solve never evaluates the objective
    if (pdef_->getIntermediateSolutionCallback() && reports_ > 0)
    {
      const ompl::base::Cost cost = path->cost(pdef_->getOptimizationObjective());
      const std::vector<const ompl::base::State*> states(path->getStates().begin(), path->getStates().end());
      for (std::size_t i = 0; i < reports_; ++i)
        pdef_->getIntermediateSolutionCallback()(this, states, cost);
    }
    return ompl::base::PlannerStatus::EXACT_SOLUTION;
  }

private:
  std::size_t reports_;
  bool wait_for_deadline_;
};

/** @brief Planning time (s) of SlowPricingTimeLimitReportsDeadlineReached: short, as only the race is under test */
constexpr double RACE_PLANNING_TIME_S = 0.2;
/**
 * @brief How long (s) SlowPricingObjective takes to price a motion: longer than RACE_PLANNING_TIME_S, so pricing a
 * solution returned at any point within the budget ends past the deadline
 */
constexpr double SLOW_PRICING_DELAY_S = 2.5 * RACE_PLANNING_TIME_S;

/**
 * @brief Path length whose motion cost takes SLOW_PRICING_DELAY_S to evaluate, as an expensive objective (clearance)
 * does. Never satisfied (path length is positive, the default threshold zero).
 */
class SlowPricingObjective : public ompl::base::PathLengthOptimizationObjective
{
public:
  using ompl::base::PathLengthOptimizationObjective::PathLengthOptimizationObjective;

  ompl::base::Cost motionCost(const ompl::base::State* s1, const ompl::base::State* s2) const override
  {
    std::this_thread::sleep_for(std::chrono::duration<double>(SLOW_PRICING_DELAY_S));
    return ompl::base::PathLengthOptimizationObjective::motionCost(s1, s2);
  }
};

/** @brief Optimizes SlowPricingObjective */
class SlowPricingProfile : public OMPLRealVectorMoveProfile
{
public:
  std::unique_ptr<ompl::base::OptimizationObjective>
  createOptimizationObjective(const ompl::geometric::SimpleSetup& simple_setup,
                              const std::shared_ptr<const Environment>& /*env*/,
                              const std::shared_ptr<const tesseract::kinematics::JointGroup>& /*manip*/,
                              const OMPLStateExtractor& /*state_extractor*/) const override
  {
    return std::make_unique<SlowPricingObjective>(simple_setup.getSpaceInformation());
  }
};

/** @brief Creates StraightPathPlanner; the type is unused by planning */
struct StraightPathConfigurator : public OMPLPlannerConfigurator
{
  StraightPathConfigurator(std::size_t reports, bool wait_for_deadline)
    : reports(reports), wait_for_deadline(wait_for_deadline)
  {
  }

  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override
  {
    return std::make_shared<StraightPathPlanner>(si, reports, wait_for_deadline);
  }
  OMPLPlannerType getType() const override { return OMPLPlannerType::RRTConnect; }

  /** @brief Intermediate-solution reports per solve */
  std::size_t reports;
  /** @brief Whether each solve waits for its termination condition before it reports and returns */
  bool wait_for_deadline;
};

/**
 * @brief RRTConnect that records, after each of its solves, the cost of the best solution the problem holds: the cost
 * the optimize loop feeds OMPLCostConvergence once per solve
 */
class CostRecordingRRTConnect : public ompl::geometric::RRTConnect
{
public:
  CostRecordingRRTConnect(const ompl::base::SpaceInformationPtr& si, std::shared_ptr<std::vector<double>> costs)
    : RRTConnect(si), costs_(std::move(costs))
  {
  }

  ompl::base::PlannerStatus solve(const ompl::base::PlannerTerminationCondition& ptc) override
  {
    const ompl::base::PlannerStatus status = ompl::geometric::RRTConnect::solve(ptc);
    if (pdef_->hasExactSolution())
      costs_->push_back(pdef_->getSolutionPath()->cost(pdef_->getOptimizationObjective()).value());
    return status;
  }

private:
  std::shared_ptr<std::vector<double>> costs_;
};

/** @brief Creates CostRecordingRRTConnect, all recording into @ref costs */
struct CostRecordingRRTConnectConfigurator : public OMPLPlannerConfigurator
{
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override
  {
    return std::make_shared<CostRecordingRRTConnect>(std::move(si), costs);
  }
  OMPLPlannerType getType() const override { return OMPLPlannerType::RRTConnect; }

  /** @brief The best cost after each solve (objective cost units), in solve order */
  std::shared_ptr<std::vector<double>> costs{ std::make_shared<std::vector<double>>() };
};

/**
 * @brief The 1-based feed at which OMPL's convergence rule declares convergence over @p costs, if any.
 *
 * An independent restatement of OMPL 1.7 CostConvergenceTerminationCondition::processNewSolution
 * (CostConvergenceTerminationCondition.cpp:53-69), the oracle for the step at which the planner's port converges.
 */
std::optional<std::size_t> convergenceStep(const std::vector<double>& costs, const OMPLCostConvergence& config)
{
  double average{ 0.0 };
  for (std::size_t feed = 1; feed <= costs.size(); ++feed)
  {
    const auto window = static_cast<double>(std::min(feed, config.solutions_window));
    const double lower = (1.0 - config.epsilon) * average;
    const double upper = (1.0 + config.epsilon) * average;
    average = ((window - 1.0) * average + costs[feed - 1]) / window;
    if (std::min(feed, config.solutions_window) == config.solutions_window && average > lower && average < upper)
      return feed;
  }
  return std::nullopt;
}

/** @brief An intermediate-solution callback a user set on the problem definition; counts its calls */
struct CountingCallback
{
  void operator()(const ompl::base::Planner* /*planner*/,
                  const std::vector<const ompl::base::State*>& /*states*/,
                  const ompl::base::Cost /*cost*/) const
  {
    ++*calls;
  }

  std::shared_ptr<std::atomic<std::size_t>> calls{ std::make_shared<std::atomic<std::size_t>>(0) };
};

/** @brief Path length; remembers the last objective it created, to check which objective a problem holds */
class RecordingObjectiveProfile : public OMPLRealVectorMoveProfile
{
public:
  std::unique_ptr<ompl::base::OptimizationObjective>
  createOptimizationObjective(const ompl::geometric::SimpleSetup& simple_setup,
                              const std::shared_ptr<const Environment>& /*env*/,
                              const std::shared_ptr<const tesseract::kinematics::JointGroup>& /*manip*/,
                              const OMPLStateExtractor& /*state_extractor*/) const override
  {
    auto objective = std::make_unique<ompl::base::PathLengthOptimizationObjective>(simple_setup.getSpaceInformation());
    created_objective = objective.get();
    return objective;
  }

  /** @brief The objective createOptimizationObjective returned last; owned by the problem definition */
  mutable const ompl::base::OptimizationObjective* created_objective{ nullptr };
};

/** @brief The planner's per-segment SimpleSetup cache, as OMPLMotionPlanner::solve passes it in PlannerResponse::data
 */
using CachedSimpleSetups = std::vector<std::shared_ptr<ompl::geometric::SimpleSetup>>;

/** @brief Whether createEnvironment places the box between START_STATE and END_STATE */
enum class Obstacle
{
  BOX,
  NONE,
};

/**
 * @brief The lbr_iiwa_14_r820, by default with a thin box between START_STATE and END_STATE.
 *
 * Obstacle::NONE is for RRTstar: with the box it put no goal state in its tree within 30 s
 * (5486 states, k-nearest 607, macOS arm64), so it never holds an exact solution there.
 */
Environment::Ptr createEnvironment(Obstacle obstacle = Obstacle::BOX)
{
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  auto env = std::make_shared<Environment>();
  std::filesystem::path urdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
  std::filesystem::path srdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
  if (!env->init(urdf_path, srdf_path, locator))
    throw std::runtime_error("Failed to initialize the lbr_iiwa_14_r820 environment");

  if (obstacle == Obstacle::NONE)
    return env;

  Link link_1("box_attached");
  auto visual = std::make_shared<Visual>();
  visual->origin = Eigen::Isometry3d::Identity();
  visual->origin.translation() = Eigen::Vector3d(0.5, 0, 0.55);
  visual->geometry = std::make_shared<tesseract::geometry::Box>(0.4, 0.001, 0.4);
  link_1.visual.push_back(visual);

  auto collision = std::make_shared<Collision>();
  collision->origin = visual->origin;
  collision->geometry = visual->geometry;
  link_1.collision.push_back(collision);

  Joint joint_1("joint_n1");
  joint_1.parent_link_id = "base_link";
  joint_1.child_link_id = link_1.getId();
  joint_1.type = JointType::FIXED;

  env->applyCommand(std::make_shared<AddLinkCommand>(link_1, joint_1));
  return env;
}

/**
 * @brief A request that plans START_STATE -> END_STATE (and back to START_STATE when @p round_trip) with @p profile
 */
PlannerRequest createRequest(const Environment::Ptr& env,
                             const std::shared_ptr<const OMPLRealVectorMoveProfile>& profile,
                             bool round_trip = false)
{
  tesseract::common::ManipulatorInfo manip;
  manip.manipulator = "manipulator";
  manip.working_frame = "base_link";
  manip.tcp_frame = "tool0";

  auto joint_group = env->getJointGroup(manip.manipulator);
  JointWaypoint wp1{ joint_group->getJointIds(),
                     Eigen::Map<const Eigen::VectorXd>(START_STATE.data(), static_cast<long>(START_STATE.size())) };
  JointWaypoint wp2{ joint_group->getJointIds(),
                     Eigen::Map<const Eigen::VectorXd>(END_STATE.data(), static_cast<long>(END_STATE.size())) };

  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(MoveInstruction(wp1, MoveInstructionType::FREESPACE, PROFILE_NAME));
  program.push_back(MoveInstruction(wp2, MoveInstructionType::FREESPACE, PROFILE_NAME));
  if (round_trip)
    program.push_back(MoveInstruction(wp1, MoveInstructionType::FREESPACE, PROFILE_NAME));

  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(OMPL_DEFAULT_NAMESPACE, PROFILE_NAME, profile);

  PlannerRequest request;
  request.instructions = generateInterpolatedProgram(program,
                                                     env,
                                                     SEED_STATE_SEGMENT_LENGTH_RAD,
                                                     SEED_TRANSLATION_SEGMENT_LENGTH_M,
                                                     SEED_ROTATION_SEGMENT_LENGTH_RAD,
                                                     SEED_STEPS_PER_SEGMENT);
  request.env = env;
  request.profiles = profiles;
  return request;
}

/** @brief A profile with the default config except for a single planner of type @p Configurator */
template <typename Profile = OMPLRealVectorMoveProfile, typename Configurator = RRTConnectConfigurator>
std::shared_ptr<Profile> createProfile()
{
  auto profile = std::make_shared<Profile>();
  profile->solver_config.planners = { std::make_shared<const Configurator>() };
  return profile;
}

/**
 * @brief Check the shipped limits of @p config, then raise its planning time to GENEROUS_PLANNING_TIME_S: a slow
 * machine (debug build with coverage, loaded cores) does not reach DEFAULT_MAX_SOLUTIONS in DEFAULT_PLANNING_TIME_S
 */
void checkDefaultLimitsAndExtendPlanningTime(OMPLSolverConfig& config)
{
  EXPECT_EQ(config.planning_time, DEFAULT_PLANNING_TIME_S);
  EXPECT_EQ(config.max_solutions, DEFAULT_MAX_SOLUTIONS);
  config.planning_time = GENEROUS_PLANNING_TIME_S;
}

/** @brief Round-trip @p profile through every cereal archive under the archive name @p name */
void testProfileSerialization(const std::shared_ptr<OMPLRealVectorMoveProfile>& profile, const std::string& name)
{
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile, OMPLRealVectorMoveProfile>(profile,
                                                                                                          name);
}

/** @brief expectedMessage's deadline_reached for a segment whose budget had run out (OMPLMotionPlanner::solve) */
constexpr bool DEADLINE_REACHED = true;
/** @brief expectedMessage's deadline_reached for a segment whose solve ended with budget left */
constexpr bool BEFORE_DEADLINE = false;

/** @brief One segment's entry in a response message: its reason token and whether its solve reached the deadline */
std::string entry(const std::string& token, bool deadline_reached)
{
  return token + " deadline_reached=" + (deadline_reached ? "true" : "false");
}

/** @brief The success message for @p entries, one per planned segment */
std::string expectedMessage(const std::vector<std::string>& entries)
{
  std::string message = "Found valid solution (termination: " + entries.front();
  for (auto it = std::next(entries.begin()); it != entries.end(); ++it)
    message += ", " + *it;
  return message + ")";
}

/** @brief The success message for one planned segment */
std::string expectedMessage(const std::string& token, bool deadline_reached)
{
  return expectedMessage(std::vector<std::string>{ entry(token, deadline_reached) });
}
}  // namespace

// Keep this test first in the file: every OMPL RNG draws its seed from one process-wide generator, so the plan
// matches the reference only when this is the first planning in its process (ctest runs each test in its own).
// It plans with a single planner: the default profile runs two RRTConnect threads that race, so their plan cannot be
// compared state by state. DefaultProfileConfigUnchanged covers the two-planner default profile.
// Where SEED_REACHES_PLANNER is false the path differs on every run, so only what holds for every plan is checked.
TEST(OMPLTermination, DefaultsUnchanged)  // NOLINT
{
  auto env = createEnvironment();
  auto profile = createProfile();
  OMPLSolverConfig default_config;
  default_config.planners = { std::make_shared<const RRTConnectConfigurator>() };
  ASSERT_EQ(profile->solver_config, default_config);
  EXPECT_FALSE(profile->solver_config.cost_threshold.has_value());
  EXPECT_FALSE(profile->solver_config.cost_convergence.has_value());
  checkDefaultLimitsAndExtendPlanningTime(profile->solver_config);

  PlannerRequest request = createRequest(env, profile);
  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(request);
  ASSERT_TRUE(response.successful) << response.message;

  // Default config: optimize with a path length objective until DEFAULT_MAX_SOLUTIONS solutions exist
  EXPECT_EQ(response.message, expectedMessage("MAX_SOLUTIONS", BEFORE_DEADLINE));

  const auto moves = response.results.flatten(&moveFilter);
  const auto expect_state = [&moves](std::size_t i, const auto& expected) {
    const Eigen::VectorXd& q = getJointPosition(moves[i].get().template as<MoveInstructionPoly>().getWaypoint());
    ASSERT_EQ(q.size(), static_cast<Eigen::Index>(expected.size()));
    for (Eigen::Index j = 0; j < q.size(); ++j)
      EXPECT_NEAR(q[j], expected[static_cast<std::size_t>(j)], REFERENCE_TOLERANCE_RAD)
          << "state " << i << ", joint " << j;
  };

  if constexpr (SEED_REACHES_PLANNER)
  {
    if (!DEFAULT_CONFIG_REFERENCE.has_value())
      FAIL() << "No DefaultsUnchanged reference is recorded for " << STANDARD_LIBRARY << ". "
             << RECORD_REFERENCE_INSTRUCTIONS;
    const JointStates& reference = *DEFAULT_CONFIG_REFERENCE;

    EXPECT_EQ(ompl::RNG::getSeed(), SEED);
    ASSERT_EQ(moves.size(), reference.size());
    for (std::size_t i = 0; i < moves.size(); ++i)
      expect_state(i, reference[i]);
  }
  else
  {
    // The path is interpolated to the seed program's states when it has fewer
    ASSERT_GE(moves.size(), static_cast<std::size_t>(SEED_STEPS_PER_SEGMENT + 1));
    expect_state(0, START_STATE);
    expect_state(moves.size() - 1, END_STATE);
  }
}

TEST(OMPLTermination, DefaultProfileConfigUnchanged)  // NOLINT
{
  // The default profile: both new options unset, and the plan ends as before, on max_solutions
  auto profile = std::make_shared<OMPLRealVectorMoveProfile>();
  EXPECT_FALSE(profile->solver_config.cost_threshold.has_value());
  EXPECT_FALSE(profile->solver_config.cost_convergence.has_value());
  checkDefaultLimitsAndExtendPlanningTime(profile->solver_config);

  auto env = createEnvironment();
  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("MAX_SOLUTIONS", BEFORE_DEADLINE));
}

TEST(OMPLTermination, ObjectiveThresholdReportsObjectiveSatisfied)  // NOLINT
{
  auto env = createEnvironment();
  auto profile = createProfile<ThresholdPathLengthProfile>();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("OBJECTIVE_SATISFIED", BEFORE_DEADLINE));
}

TEST(OMPLTermination, CostThresholdReportsCostThreshold)  // NOLINT
{
  auto env = createEnvironment();
  auto profile = createProfile();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_threshold = PATH_LENGTH_THRESHOLD_RAD;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_THRESHOLD", BEFORE_DEADLINE));
}

TEST(OMPLTermination, CostThresholdEndsOptimizingPlannerSolve)  // NOLINT
{
  // RRTstar keeps improving inside one solve until its termination condition fires. A reachable threshold must end
  // that solve, not wait for the deadline.
  auto env = createEnvironment(Obstacle::NONE);
  auto profile = createProfile<OMPLRealVectorMoveProfile, RRTstarConfigurator>();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_threshold = PATH_LENGTH_THRESHOLD_RAD;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  const auto start = std::chrono::steady_clock::now();
  PlannerResponse response = planner.solve(createRequest(env, profile));
  const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_THRESHOLD", BEFORE_DEADLINE));
  // Evidence that the threshold, not the deadline, ended the solve; the reason above is the gate
  EXPECT_LT(elapsed_s, GENEROUS_PLANNING_TIME_S);
}

TEST(OMPLTermination, CostThresholdMetAtDeadlineReportsCostThreshold)  // NOLINT
{
  // RunsToDeadlinePlanner holds a solution that meets the threshold but only returns when the deadline fires. The
  // reason names the criterion the solution meets, COST_THRESHOLD; that the deadline ended the solve is reported
  // next to it.
  auto env = createEnvironment();
  auto profile = createProfile<OMPLRealVectorMoveProfile, RunsToDeadlineConfigurator>();
  profile->solver_config.planning_time = SHORT_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_threshold = PATH_LENGTH_THRESHOLD_RAD;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_THRESHOLD", DEADLINE_REACHED));
}

TEST(OMPLTermination, ApproximateSolutionNeverMeetsCostThreshold)  // NOLINT
{
  // With the box, RRTstar holds only an approximate solution (see createEnvironment). Its cost beats the threshold,
  // but an approximate solution does not reach the goal, so the threshold must not end the loop or name it.
  auto env = createEnvironment();
  auto profile = createProfile<OMPLRealVectorMoveProfile, RRTstarConfigurator>();
  profile->solver_config.planning_time = SHORT_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_threshold = PATH_LENGTH_THRESHOLD_RAD;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  EXPECT_FALSE(response.successful);
  EXPECT_EQ(response.message, "Failed to find valid solution: termination: " + entry("TIME_LIMIT", DEADLINE_REACHED));
}

TEST(OMPLTermination, UnreachableCostThresholdReportsTimeLimit)  // NOLINT
{
  auto env = createEnvironment();
  auto profile = createProfile<OMPLRealVectorMoveProfile, SolvesDespiteDeadlineConfigurator>();
  profile->solver_config.planning_time = SHORT_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_threshold = UNREACHABLE_PATH_LENGTH_THRESHOLD_RAD;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("TIME_LIMIT", DEADLINE_REACHED));
}

TEST(OMPLTermination, CostThresholdRespectsMaximizingObjective)  // NOLINT
{
  auto env = createEnvironment();
  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);

  {  // Every path is at least this long, so under maximization every solution meets it
    auto profile = createProfile<MaximizePathLengthProfile>();
    profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
    profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
    profile->solver_config.cost_threshold = MAXIMIZING_REACHABLE_THRESHOLD_RAD;
    PlannerResponse response = planner.solve(createRequest(env, profile));
    ASSERT_TRUE(response.successful) << response.message;
    EXPECT_EQ(response.message, expectedMessage("COST_THRESHOLD", BEFORE_DEADLINE));
  }

  {  // No path is this long, so under maximization no solution meets it
    auto profile = createProfile<MaximizePathLengthProfile, SolvesDespiteDeadlineConfigurator>();
    profile->solver_config.planning_time = SHORT_PLANNING_TIME_S;
    profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
    profile->solver_config.cost_threshold = MAXIMIZING_UNREACHABLE_THRESHOLD_RAD;
    PlannerResponse response = planner.solve(createRequest(env, profile));
    ASSERT_TRUE(response.successful) << response.message;
    EXPECT_EQ(response.message, expectedMessage("TIME_LIMIT", DEADLINE_REACHED));
  }
}

TEST(OMPLTermination, ObjectiveSatisfiedTakesPrecedenceOverCostThreshold)  // NOLINT
{
  // Both the objective's own threshold and cost_threshold accept the first solution
  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);

  for (const bool optimizing_planner : { false, true })
  {
    auto env = createEnvironment(optimizing_planner ? Obstacle::NONE : Obstacle::BOX);
    auto profile = optimizing_planner ? createProfile<ThresholdPathLengthProfile, RRTstarConfigurator>() :
                                        createProfile<ThresholdPathLengthProfile>();
    profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
    profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
    profile->solver_config.cost_threshold = PATH_LENGTH_THRESHOLD_RAD;
    PlannerResponse response = planner.solve(createRequest(env, profile));
    ASSERT_TRUE(response.successful) << response.message;
    EXPECT_EQ(response.message, expectedMessage("OBJECTIVE_SATISFIED", BEFORE_DEADLINE))
        << "optimizing planner: " << optimizing_planner;
  }
}

TEST(OMPLTermination, CostThresholdRestoresProfileObjective)  // NOLINT
{
  // While cost_threshold is set the planners see the profile's objective wrapped. The cached problem definition must
  // hold the profile's own objective again after the solve, whether the solve succeeded or threw.
  auto env = createEnvironment();
  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);

  auto profile = createProfile<RecordingObjectiveProfile>();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_threshold = PATH_LENGTH_THRESHOLD_RAD;

  // Success
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_THRESHOLD", BEFORE_DEADLINE));
  ASSERT_NE(profile->created_objective, nullptr);
  const auto cached = std::static_pointer_cast<CachedSimpleSetups>(response.data);
  ASSERT_NE(cached, nullptr);
  ASSERT_EQ(cached->size(), 1U);
  const ompl::base::ProblemDefinitionPtr& pdef = cached->front()->getProblemDefinition();
  EXPECT_EQ(pdef->getOptimizationObjective().get(), profile->created_objective);

  // Exception: plan the same cached problem again with a planner that throws
  profile->solver_config.planners = { std::make_shared<const RRTConnectConfigurator>(),
                                      std::make_shared<const OmplExceptionConfigurator>() };
  PlannerRequest request = createRequest(env, profile);
  request.data = response.data;
  EXPECT_THROW(planner.solve(request), ompl::Exception);  // NOLINT
  EXPECT_EQ(pdef->getOptimizationObjective().get(), profile->created_objective);
}

TEST(OMPLTermination, CostConvergenceEndsBeforePlanningTime)  // NOLINT
{
  auto env = createEnvironment();
  auto profile = createProfile();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_convergence = OMPLCostConvergence{};

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  const auto start = std::chrono::steady_clock::now();
  PlannerResponse response = planner.solve(createRequest(env, profile));
  const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_CONVERGED", BEFORE_DEADLINE));
  // Evidence that convergence, not the deadline, ended the solve; the reason above is the gate
  EXPECT_LT(elapsed_s, GENEROUS_PLANNING_TIME_S);
}

TEST(OMPLTermination, CostConvergenceEndsEITstarSolve)  // NOLINT
{
  // EIT* spends the whole planning time in one solve and reports every improvement through the intermediate-solution
  // callback. Convergence must end that solve, not wait for the deadline.
  auto env = createEnvironment();
  auto profile = createProfile<OMPLRealVectorMoveProfile, EITstarConfigurator>();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_convergence = anytimeConvergence();

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  const auto start = std::chrono::steady_clock::now();
  PlannerResponse response = planner.solve(createRequest(env, profile));
  const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_CONVERGED", BEFORE_DEADLINE));
  // Evidence that convergence, not the deadline, ended the solve; the reason above is the gate
  EXPECT_LT(elapsed_s, GENEROUS_PLANNING_TIME_S);
}

TEST(OMPLTermination, CostConvergenceEndsAITstarSolve)  // NOLINT
{
  // As CostConvergenceEndsEITstarSolve, for AIT*. RRTstar reports through the callback too, but not usefully here:
  // without the box its first solution is the straight line, the optimum, so it reports once and never converges.
  auto env = createEnvironment();
  auto profile = createProfile<OMPLRealVectorMoveProfile, AITstarConfigurator>();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_convergence = anytimeConvergence();

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  const auto start = std::chrono::steady_clock::now();
  PlannerResponse response = planner.solve(createRequest(env, profile));
  const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_CONVERGED", BEFORE_DEADLINE));
  // Evidence that convergence, not the deadline, ended the solve; the reason above is the gate
  EXPECT_LT(elapsed_s, GENEROUS_PLANNING_TIME_S);
}

TEST(OMPLTermination, CostConvergenceFeedsFirstSolutionPlannerOncePerSolve)  // NOLINT
{
  // RRTConnect reports no intermediate solutions, so each solve of the optimize loop feeds its best cost once. The
  // loop must end on exactly the solve at which OMPL's rule converges over those costs.
  auto env = createEnvironment();
  auto configurator = std::make_shared<CostRecordingRRTConnectConfigurator>();
  auto profile = createProfile();
  profile->solver_config.planners = { configurator };
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  const OMPLCostConvergence convergence;
  profile->solver_config.cost_convergence = convergence;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_CONVERGED", BEFORE_DEADLINE));

  const std::vector<double>& costs = *configurator->costs;
  EXPECT_EQ(convergenceStep(costs, convergence), std::optional<std::size_t>(costs.size()));

  // One solution per solve, so the problem holds as many solutions as there were feeds
  const auto cached = std::static_pointer_cast<CachedSimpleSetups>(response.data);
  ASSERT_NE(cached, nullptr);
  ASSERT_EQ(cached->size(), 1U);
  EXPECT_EQ(cached->front()->getProblemDefinition()->getSolutionCount(), costs.size());
}

TEST(OMPLTermination, CostConvergenceFeedsReportedSolutionOnce)  // NOLINT
{
  // Each solve returns one solution and reports it once through the intermediate-solution callback. A solution fed
  // through the callback must not be fed again after its solve: convergence on equal costs then takes exactly
  // solutions_window solves, where a double feed would take half as many.
  const OMPLCostConvergence convergence;
  for (const std::size_t reports : { std::size_t{ 0 }, std::size_t{ 1 } })
  {
    auto env = createEnvironment(Obstacle::NONE);
    auto profile = createProfile();
    profile->solver_config.planners = { std::make_shared<const StraightPathConfigurator>(reports, false) };
    profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
    profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
    profile->solver_config.cost_convergence = convergence;

    OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
    PlannerResponse response = planner.solve(createRequest(env, profile));
    ASSERT_TRUE(response.successful) << response.message;
    EXPECT_EQ(response.message, expectedMessage("COST_CONVERGED", BEFORE_DEADLINE)) << "reports per solve: " << reports;

    const auto cached = std::static_pointer_cast<CachedSimpleSetups>(response.data);
    ASSERT_NE(cached, nullptr);
    ASSERT_EQ(cached->size(), 1U);
    EXPECT_EQ(cached->front()->getProblemDefinition()->getSolutionCount(), convergence.solutions_window)
        << "reports per solve: " << reports;
  }
}

TEST(OMPLTermination, CostConvergenceChainsAndRestoresUserCallback)  // NOLINT
{
  // While cost_convergence is set, the optimize loop takes the problem definition's intermediate-solution callback.
  // A callback the user set must still be called, and must be the problem definition's callback again after the
  // solve, whether the solve succeeded or threw.
  auto env = createEnvironment(Obstacle::NONE);
  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);

  const OMPLCostConvergence convergence;
  auto profile = createProfile();
  profile->solver_config.planners = { std::make_shared<const StraightPathConfigurator>(1, false) };
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_convergence = convergence;

  // A first solve builds the cached problem; it had no callback, and has none after
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  const auto cached = std::static_pointer_cast<CachedSimpleSetups>(response.data);
  ASSERT_NE(cached, nullptr);
  ASSERT_EQ(cached->size(), 1U);
  const ompl::base::ProblemDefinitionPtr& pdef = cached->front()->getProblemDefinition();
  EXPECT_FALSE(static_cast<bool>(pdef->getIntermediateSolutionCallback()));

  // Success: one report per solve, and convergence after solutions_window solves
  const CountingCallback user_callback;
  pdef->setIntermediateSolutionCallback(user_callback);
  PlannerRequest request = createRequest(env, profile);
  request.data = response.data;
  response = planner.solve(request);
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_CONVERGED", BEFORE_DEADLINE));
  EXPECT_EQ(user_callback.calls->load(), convergence.solutions_window);
  EXPECT_NE(pdef->getIntermediateSolutionCallback().target<CountingCallback>(), nullptr);

  // Exception: plan the same cached problem again with a planner that throws
  profile->solver_config.planners = { std::make_shared<const StraightPathConfigurator>(1, false),
                                      std::make_shared<const OmplExceptionConfigurator>() };
  request = createRequest(env, profile);
  request.data = response.data;
  EXPECT_THROW(planner.solve(request), ompl::Exception);  // NOLINT
  EXPECT_NE(pdef->getIntermediateSolutionCallback().target<CountingCallback>(), nullptr);
}

TEST(OMPLTermination, CostConvergedAtDeadlineReportsCostConverged)  // NOLINT
{
  // The planner reports solutions_window equal-cost solutions only once the deadline has fired, so convergence is
  // reached in the solve that the deadline ended. The reason names the criterion, COST_CONVERGED; that the deadline
  // ended the solve is reported next to it.
  auto env = createEnvironment(Obstacle::NONE);
  const OMPLCostConvergence convergence;
  auto profile = createProfile();
  profile->solver_config.planners = { std::make_shared<const StraightPathConfigurator>(convergence.solutions_window,
                                                                                       true) };
  profile->solver_config.planning_time = SHORT_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_convergence = convergence;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_CONVERGED", DEADLINE_REACHED));
}

TEST(OMPLTermination, CostThresholdTakesPrecedenceOverCostConvergence)  // NOLINT
{
  // One solve returns a solution that meets the threshold and reports it solutions_window times, so convergence holds
  // after that solve too. The fixed precedence names the threshold.
  auto env = createEnvironment(Obstacle::NONE);
  const OMPLCostConvergence convergence;
  auto profile = createProfile();
  profile->solver_config.planners = { std::make_shared<const StraightPathConfigurator>(convergence.solutions_window,
                                                                                       false) };
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;
  profile->solver_config.cost_threshold = PATH_LENGTH_THRESHOLD_RAD;
  profile->solver_config.cost_convergence = convergence;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_THRESHOLD", BEFORE_DEADLINE));
}

TEST(OMPLTermination, CostConvergenceTakesPrecedenceOverMaxSolutions)  // NOLINT
{
  // One solve returns one solution, reaching max_solutions = 1, and reports it solutions_window times, so convergence
  // holds after that solve too. The fixed precedence names convergence.
  auto env = createEnvironment(Obstacle::NONE);
  const OMPLCostConvergence convergence;
  auto profile = createProfile();
  profile->solver_config.planners = { std::make_shared<const StraightPathConfigurator>(convergence.solutions_window,
                                                                                       false) };
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.max_solutions = 1;
  profile->solver_config.cost_convergence = convergence;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("COST_CONVERGED", BEFORE_DEADLINE));
}

TEST(OMPLTermination, AnytimePlannerSolutionCountAtDeadlineReportsTimeLimit)  // NOLINT
{
  // EIT* files every improvement into the problem definition within its one solve, which only the deadline ends. Its
  // solution count reaching max_solutions inside that solve is bookkeeping, not the loop stopping on the count: with
  // no criterion set, the reason is TIME_LIMIT.
  auto env = createEnvironment();
  auto profile = createProfile<OMPLRealVectorMoveProfile, SolvesDespiteDeadlineEITstarConfigurator>();
  profile->solver_config.planning_time = SHORT_PLANNING_TIME_S;
  profile->solver_config.max_solutions = ANYTIME_REACHABLE_MAX_SOLUTIONS;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("TIME_LIMIT", DEADLINE_REACHED));

  // The case under test: the solve did collect max_solutions solutions
  const auto cached = std::static_pointer_cast<CachedSimpleSetups>(response.data);
  ASSERT_NE(cached, nullptr);
  ASSERT_EQ(cached->size(), 1U);
  EXPECT_GE(cached->front()->getProblemDefinition()->getSolutionCount(),
            static_cast<std::size_t>(profile->solver_config.max_solutions));
}

TEST(OMPLTermination, TimeLimitReported)  // NOLINT
{
  auto env = createEnvironment();
  auto profile = createProfile<OMPLRealVectorMoveProfile, SolvesDespiteDeadlineConfigurator>();
  profile->solver_config.planning_time = SHORT_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("TIME_LIMIT", DEADLINE_REACHED));
}

TEST(OMPLTermination, SlowPricingTimeLimitReportsDeadlineReached)  // NOLINT
{
  // The first-solution planner returns its solution at once, well before the deadline; pricing that solution then
  // takes longer than the whole budget, so the loop ends on its own deadline check with no criterion met. The budget
  // ran out, so TIME_LIMIT carries deadline_reached=true, whatever the last solve's own return time.
  auto env = createEnvironment(Obstacle::NONE);
  auto profile = createProfile<SlowPricingProfile>();
  profile->solver_config.planners = { std::make_shared<const StraightPathConfigurator>(0, false) };
  profile->solver_config.planning_time = RACE_PLANNING_TIME_S;
  profile->solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("TIME_LIMIT", DEADLINE_REACHED));
}

TEST(OMPLTermination, FirstSolutionWhenNotOptimizing)  // NOLINT
{
  auto env = createEnvironment();
  auto profile = createProfile();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.optimize = false;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("FIRST_SOLUTION", BEFORE_DEADLINE));

  // The first solution must beat PATH_LENGTH_THRESHOLD_RAD for the threshold tests to test the threshold
  double path_length_rad{ 0.0 };
  const auto moves = response.results.flatten(&moveFilter);
  for (std::size_t i = 1; i < moves.size(); ++i)
    path_length_rad += (getJointPosition(moves[i].get().as<MoveInstructionPoly>().getWaypoint()) -
                        getJointPosition(moves[i - 1].get().as<MoveInstructionPoly>().getWaypoint()))
                           .norm();
  EXPECT_LT(path_length_rad, PATH_LENGTH_THRESHOLD_RAD);
}

TEST(OMPLTermination, NoObjectiveReported)  // NOLINT
{
  auto env = createEnvironment();
  auto profile = createProfile<NoObjectiveProfile>();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message, expectedMessage("NO_OBJECTIVE", BEFORE_DEADLINE));
}

TEST(OMPLTermination, OneReasonPerPlannedSegment)  // NOLINT
{
  auto env = createEnvironment();
  auto profile = createProfile();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.optimize = false;

  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(createRequest(env, profile, true));
  ASSERT_TRUE(response.successful) << response.message;
  EXPECT_EQ(response.message,
            expectedMessage({ entry("FIRST_SOLUTION", BEFORE_DEADLINE), entry("FIRST_SOLUTION", BEFORE_DEADLINE) }));
}

TEST(OMPLTermination, ConvergenceRequiresOptimize)  // NOLINT
{
  auto env = createEnvironment();
  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);

  {
    auto profile = createProfile();
    profile->solver_config.optimize = false;
    profile->solver_config.cost_convergence = OMPLCostConvergence{};
    PlannerResponse response = planner.solve(createRequest(env, profile));
    EXPECT_FALSE(response.successful);
    EXPECT_EQ(response.message, "Failed invalid input: cost_threshold/cost_convergence require optimize = true");
  }

  {
    auto profile = createProfile();
    profile->solver_config.optimize = false;
    profile->solver_config.cost_threshold = PATH_LENGTH_THRESHOLD_RAD;
    PlannerResponse response = planner.solve(createRequest(env, profile));
    EXPECT_FALSE(response.successful);
    EXPECT_EQ(response.message, "Failed invalid input: cost_threshold/cost_convergence require optimize = true");
  }
}

TEST(OMPLTermination, InvalidCostTerminationRejected)  // NOLINT
{
  auto env = createEnvironment();
  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);

  {
    auto profile = createProfile();
    profile->solver_config.cost_convergence = OMPLCostConvergence{};
    profile->solver_config.cost_convergence->solutions_window = 0;
    PlannerResponse response = planner.solve(createRequest(env, profile));
    EXPECT_FALSE(response.successful);
    EXPECT_EQ(response.message, "Failed invalid input: cost_convergence.solutions_window must be at least 1");
  }

  for (const double epsilon : { 0.0, -0.1, std::numeric_limits<double>::quiet_NaN() })
  {
    auto profile = createProfile();
    profile->solver_config.cost_convergence = OMPLCostConvergence{};
    profile->solver_config.cost_convergence->epsilon = epsilon;
    PlannerResponse response = planner.solve(createRequest(env, profile));
    EXPECT_FALSE(response.successful);
    EXPECT_EQ(response.message, "Failed invalid input: cost_convergence.epsilon must be positive and finite");
  }

  {
    auto profile = createProfile();
    profile->solver_config.cost_threshold = std::numeric_limits<double>::infinity();
    PlannerResponse response = planner.solve(createRequest(env, profile));
    EXPECT_FALSE(response.successful);
    EXPECT_EQ(response.message, "Failed invalid input: cost_threshold must be finite");
  }
}

TEST(OMPLTermination, WorkerExceptionPropagatesFromSolve)  // NOLINT
{
  auto env = createEnvironment();
  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);

  // RRTstar prices motions with the objective inside its own solve, which runs on a planner thread. Two planners,
  // so both workers throw and the first captured exception wins.
  auto profile = std::make_shared<ThrowingObjectiveProfile>();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.planners = { std::make_shared<const RRTstarConfigurator>(),
                                      std::make_shared<const RRTstarConfigurator>() };
  EXPECT_THROW(planner.solve(createRequest(env, profile)), StateCostTestError);  // NOLINT

  // The process survived, and the planner still plans
  PlannerResponse response = planner.solve(createRequest(env, createProfile()));
  EXPECT_TRUE(response.successful) << response.message;
}

TEST(OMPLTermination, OmplExceptionPropagatesFromSolve)  // NOLINT
{
  // Ratified behaviour change: ompl::tools::ParallelPlan logged and swallowed an ompl::Exception from a planner's
  // solve, and the other planners kept planning. Now it stops the other planners and propagates from solve, even
  // when another planner could have found a plan.
  auto env = createEnvironment();
  OMPLMotionPlanner planner(OMPL_DEFAULT_NAMESPACE);

  auto profile = std::make_shared<OMPLRealVectorMoveProfile>();
  profile->solver_config.planning_time = GENEROUS_PLANNING_TIME_S;
  profile->solver_config.optimize = false;
  profile->solver_config.planners = { std::make_shared<const RRTConnectConfigurator>(),
                                      std::make_shared<const OmplExceptionConfigurator>() };
  EXPECT_THROW(planner.solve(createRequest(env, profile)), ompl::Exception);  // NOLINT
}

TEST(OMPLTermination, TerminationReasonStringRoundTrip)  // NOLINT
{
  const std::vector<std::pair<OMPLTerminationReason, std::string>> tokens = {
    { OMPLTerminationReason::FIRST_SOLUTION, "FIRST_SOLUTION" },
    { OMPLTerminationReason::NO_OBJECTIVE, "NO_OBJECTIVE" },
    { OMPLTerminationReason::OBJECTIVE_SATISFIED, "OBJECTIVE_SATISFIED" },
    { OMPLTerminationReason::COST_THRESHOLD, "COST_THRESHOLD" },
    { OMPLTerminationReason::COST_CONVERGED, "COST_CONVERGED" },
    { OMPLTerminationReason::MAX_SOLUTIONS, "MAX_SOLUTIONS" },
    { OMPLTerminationReason::TIME_LIMIT, "TIME_LIMIT" },
  };
  for (const auto& [reason, token] : tokens)
  {
    EXPECT_EQ(toString(reason), token);
    EXPECT_EQ(terminationReasonFromString(token), reason);
  }

  EXPECT_THROW(terminationReasonFromString("time_limit"), std::invalid_argument);  // NOLINT
  EXPECT_THROW(terminationReasonFromString(""), std::invalid_argument);            // NOLINT
}

TEST(OMPLTermination, SolverConfigCostTerminationEqualityAndSerialization)  // NOLINT
{
  const OMPLSolverConfig defaults;
  EXPECT_FALSE(defaults.cost_threshold.has_value());
  EXPECT_FALSE(defaults.cost_convergence.has_value());

  const OMPLCostConvergence convergence;
  EXPECT_EQ(convergence.solutions_window, 10U);
  EXPECT_DOUBLE_EQ(convergence.epsilon, 0.1);

  {  // Each new field makes the configs differ
    OMPLSolverConfig with_threshold;
    with_threshold.cost_threshold = PATH_LENGTH_THRESHOLD_RAD;
    EXPECT_NE(defaults, with_threshold);

    OMPLSolverConfig other_threshold = with_threshold;
    other_threshold.cost_threshold = 2 * PATH_LENGTH_THRESHOLD_RAD;
    EXPECT_NE(with_threshold, other_threshold);

    OMPLSolverConfig with_convergence;
    with_convergence.cost_convergence = OMPLCostConvergence{};
    EXPECT_NE(defaults, with_convergence);

    OMPLSolverConfig other_window = with_convergence;
    other_window.cost_convergence->solutions_window = 2 * convergence.solutions_window;
    EXPECT_NE(with_convergence, other_window);

    OMPLSolverConfig other_epsilon = with_convergence;
    other_epsilon.cost_convergence->epsilon = 2 * convergence.epsilon;
    EXPECT_NE(with_convergence, other_epsilon);
  }

  {  // Unset and set fields round-trip through every archive
    auto unset = std::make_shared<OMPLRealVectorMoveProfile>();
    testProfileSerialization(unset, "ompl_move_profile_cost_termination_unset");

    auto set = std::make_shared<OMPLRealVectorMoveProfile>();
    set->solver_config.cost_threshold = PATH_LENGTH_THRESHOLD_RAD;
    OMPLCostConvergence set_convergence;
    set_convergence.solutions_window = 2 * convergence.solutions_window;
    set_convergence.epsilon = 2 * convergence.epsilon;
    set->solver_config.cost_convergence = set_convergence;
    testProfileSerialization(set, "ompl_move_profile_cost_termination_set");
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  // Set the randomization seed for the planners to get repeatable results
  ompl::RNG::setSeed(SEED);

  return RUN_ALL_TESTS();
}
