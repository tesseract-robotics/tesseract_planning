/**
 * @file ompl_planner_configurator.h
 * @brief Tesseract OMPL planner configurator.
 *
 * If a settings class does not exist for a planner available
 * in ompl you may simply create your own that has an apply
 * method that takes the specific planner you would like to use
 * and construct the OMPLFreespacePlanner with the desired planner
 * and newly created config class and everything should work.
 *
 * @author Levi Armstrong
 * @date February 1, 2020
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
#ifndef TESSERACT_MOTION_PLANNERS_OMPL_PLANNER_CONFIGURATOR_H
#define TESSERACT_MOTION_PLANNERS_OMPL_PLANNER_CONFIGURATOR_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <cstddef>
#include <memory>
#include <limits>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/fwd.h>

namespace ompl::base
{
class Planner;
using PlannerPtr = std::shared_ptr<Planner>;
class SpaceInformation;
using SpaceInformationPtr = std::shared_ptr<SpaceInformation>;
}  // namespace ompl::base
namespace tesseract::motion_planners
{
enum class OMPLPlannerType
{
  SBL = 0,
  EST = 1,
  LBKPIECE1 = 2,
  BKPIECE1 = 3,
  KPIECE1 = 4,
  BiTRRT = 5,
  RRT = 6,
  RRTConnect = 7,
  RRTstar = 8,
  TRRT = 9,
  PRM = 10,
  PRMstar = 11,
  LazyPRMstar = 12,
  SPARS = 13,
  BITstar = 14,
  AITstar = 15,
  EITstar = 16
};

struct OMPLPlannerConfigurator
{
  using Ptr = std::shared_ptr<OMPLPlannerConfigurator>;
  using ConstPtr = std::shared_ptr<const OMPLPlannerConfigurator>;

  OMPLPlannerConfigurator() = default;
  virtual ~OMPLPlannerConfigurator() = default;
  OMPLPlannerConfigurator(const OMPLPlannerConfigurator&) = default;
  OMPLPlannerConfigurator& operator=(const OMPLPlannerConfigurator&) = default;
  OMPLPlannerConfigurator(OMPLPlannerConfigurator&&) = default;
  OMPLPlannerConfigurator& operator=(OMPLPlannerConfigurator&&) = default;

  virtual ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const = 0;

  virtual OMPLPlannerType getType() const = 0;
};

struct SBLConfigurator : public OMPLPlannerConfigurator
{
  SBLConfigurator() = default;
  ~SBLConfigurator() override = default;
  SBLConfigurator(const SBLConfigurator&) = default;
  SBLConfigurator& operator=(const SBLConfigurator&) = default;
  SBLConfigurator(SBLConfigurator&&) = default;
  SBLConfigurator& operator=(SBLConfigurator&&) = default;

  /** @brief Max motion added to tree */
  double range = 0;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct ESTConfigurator : public OMPLPlannerConfigurator
{
  ESTConfigurator() = default;
  ~ESTConfigurator() override = default;
  ESTConfigurator(const ESTConfigurator&) = default;
  ESTConfigurator& operator=(const ESTConfigurator&) = default;
  ESTConfigurator(ESTConfigurator&&) = default;
  ESTConfigurator& operator=(ESTConfigurator&&) = default;

  /** @brief Max motion added to tree */
  double range = 0;

  /** @brief When close to goal select goal, with this probability. */
  double goal_bias = 0.05;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct LBKPIECE1Configurator : public OMPLPlannerConfigurator
{
  LBKPIECE1Configurator() = default;
  ~LBKPIECE1Configurator() override = default;
  LBKPIECE1Configurator(const LBKPIECE1Configurator&) = default;
  LBKPIECE1Configurator& operator=(const LBKPIECE1Configurator&) = default;
  LBKPIECE1Configurator(LBKPIECE1Configurator&&) = default;
  LBKPIECE1Configurator& operator=(LBKPIECE1Configurator&&) = default;

  /** @brief Max motion added to tree */
  double range = 0;

  /** @brief Fraction of time focused on boarder (0.0,1.] */
  double border_fraction = 0.9;

  /** @brief Accept partially valid moves above fraction. */
  double min_valid_path_fraction = 0.5;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct BKPIECE1Configurator : public OMPLPlannerConfigurator
{
  BKPIECE1Configurator() = default;
  ~BKPIECE1Configurator() override = default;
  BKPIECE1Configurator(const BKPIECE1Configurator&) = default;
  BKPIECE1Configurator& operator=(const BKPIECE1Configurator&) = default;
  BKPIECE1Configurator(BKPIECE1Configurator&&) = default;
  BKPIECE1Configurator& operator=(BKPIECE1Configurator&&) = default;

  /** @brief Max motion added to tree */
  double range = 0;

  /** @brief Fraction of time focused on boarder (0.0,1.] */
  double border_fraction = 0.9;

  /** @brief When extending motion fails, scale score by factor. */
  double failed_expansion_score_factor = 0.5;

  /** @brief Accept partially valid moves above fraction. */
  double min_valid_path_fraction = 0.5;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct KPIECE1Configurator : public OMPLPlannerConfigurator
{
  KPIECE1Configurator() = default;
  ~KPIECE1Configurator() override = default;
  KPIECE1Configurator(const KPIECE1Configurator&) = default;
  KPIECE1Configurator& operator=(const KPIECE1Configurator&) = default;
  KPIECE1Configurator(KPIECE1Configurator&&) = default;
  KPIECE1Configurator& operator=(KPIECE1Configurator&&) = default;

  /** @brief Max motion added to tree */
  double range = 0;

  /** @brief When close to goal select goal, with this probability. */
  double goal_bias = 0.05;

  /** @brief Fraction of time focused on boarder (0.0,1.] */
  double border_fraction = 0.9;

  /** @brief When extending motion fails, scale score by factor. */
  double failed_expansion_score_factor = 0.5;

  /** @brief Accept partially valid moves above fraction. */
  double min_valid_path_fraction = 0.5;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct BiTRRTConfigurator : public OMPLPlannerConfigurator
{
  BiTRRTConfigurator() = default;
  ~BiTRRTConfigurator() override = default;
  BiTRRTConfigurator(const BiTRRTConfigurator&) = default;
  BiTRRTConfigurator& operator=(const BiTRRTConfigurator&) = default;
  BiTRRTConfigurator(BiTRRTConfigurator&&) = default;
  BiTRRTConfigurator& operator=(BiTRRTConfigurator&&) = default;

  /** @brief Max motion added to tree */
  double range = 0;

  /** @brief How much to increase or decrease temp. */
  double temp_change_factor = 0.1;

  /** @brief Any motion cost that is not better than this cost (according to the optimization objective) will not be
   * expanded by the planner.  */
  double cost_threshold = std::numeric_limits<double>::infinity();

  /** @brief Initial temperature. */
  double init_temperature = 100.;

  /** @brief Dist new state to nearest neighbor to disqualify as frontier. */
  double frontier_threshold = 0.0;

  /** @brief 1/10, or 1 nonfrontier for every 10 frontier. */
  double frontier_node_ratio = 0.1;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct RRTConfigurator : public OMPLPlannerConfigurator
{
  RRTConfigurator() = default;
  ~RRTConfigurator() override = default;
  RRTConfigurator(const RRTConfigurator&) = default;
  RRTConfigurator& operator=(const RRTConfigurator&) = default;
  RRTConfigurator(RRTConfigurator&&) = default;
  RRTConfigurator& operator=(RRTConfigurator&&) = default;

  /** @brief Max motion added to tree */
  double range = 0;

  /** @brief When close to goal select goal, with this probability. */
  double goal_bias = 0.05;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct RRTConnectConfigurator : public OMPLPlannerConfigurator
{
  RRTConnectConfigurator() = default;
  ~RRTConnectConfigurator() override = default;
  RRTConnectConfigurator(const RRTConnectConfigurator&) = default;
  RRTConnectConfigurator& operator=(const RRTConnectConfigurator&) = default;
  RRTConnectConfigurator(RRTConnectConfigurator&&) = default;
  RRTConnectConfigurator& operator=(RRTConnectConfigurator&&) = default;

  /** @brief Max motion added to tree */
  double range = 0;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct RRTstarConfigurator : public OMPLPlannerConfigurator
{
  RRTstarConfigurator() = default;
  ~RRTstarConfigurator() override = default;
  RRTstarConfigurator(const RRTstarConfigurator&) = default;
  RRTstarConfigurator& operator=(const RRTstarConfigurator&) = default;
  RRTstarConfigurator(RRTstarConfigurator&&) = default;
  RRTstarConfigurator& operator=(RRTstarConfigurator&&) = default;

  /** @brief Max motion added to tree */
  double range = 0;

  /** @brief When close to goal select goal, with this probability. */
  double goal_bias = 0.05;

  /** @brief Stop collision checking as soon as C-free parent found. */
  bool delay_collision_checking = true;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct TRRTConfigurator : public OMPLPlannerConfigurator
{
  TRRTConfigurator() = default;
  ~TRRTConfigurator() override = default;
  TRRTConfigurator(const TRRTConfigurator&) = default;
  TRRTConfigurator& operator=(const TRRTConfigurator&) = default;
  TRRTConfigurator(TRRTConfigurator&&) = default;
  TRRTConfigurator& operator=(TRRTConfigurator&&) = default;

  /** @brief Max motion added to tree */
  double range = 0;

  /** @brief When close to goal select goal, with this probability. */
  double goal_bias = 0.05;

  /** @brief How much to increase or decrease temp. */
  double temp_change_factor = 2.0;

  /** @brief Initial temperature. */
  double init_temperature = 10e-6;

  /** @brief Dist new state to nearest neighbor to disqualify as frontier. */
  double frontier_threshold = 0.0;

  /** @brief 1/10, or 1 nonfrontier for every 10 frontier. */
  double frontier_node_ratio = 0.1;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct PRMConfigurator : public OMPLPlannerConfigurator
{
  PRMConfigurator() = default;
  ~PRMConfigurator() override = default;
  PRMConfigurator(const PRMConfigurator&) = default;
  PRMConfigurator& operator=(const PRMConfigurator&) = default;
  PRMConfigurator(PRMConfigurator&&) = default;
  PRMConfigurator& operator=(PRMConfigurator&&) = default;

  /** @brief Use k nearest neighbors. */
  int max_nearest_neighbors = 10;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct PRMstarConfigurator : public OMPLPlannerConfigurator
{
  PRMstarConfigurator() = default;
  ~PRMstarConfigurator() override = default;
  PRMstarConfigurator(const PRMstarConfigurator&) = default;
  PRMstarConfigurator& operator=(const PRMstarConfigurator&) = default;
  PRMstarConfigurator(PRMstarConfigurator&&) = default;
  PRMstarConfigurator& operator=(PRMstarConfigurator&&) = default;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct LazyPRMstarConfigurator : public OMPLPlannerConfigurator
{
  LazyPRMstarConfigurator() = default;
  ~LazyPRMstarConfigurator() override = default;
  LazyPRMstarConfigurator(const LazyPRMstarConfigurator&) = default;
  LazyPRMstarConfigurator& operator=(const LazyPRMstarConfigurator&) = default;
  LazyPRMstarConfigurator(LazyPRMstarConfigurator&&) = default;
  LazyPRMstarConfigurator& operator=(LazyPRMstarConfigurator&&) = default;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

struct SPARSConfigurator : public OMPLPlannerConfigurator
{
  SPARSConfigurator() = default;
  ~SPARSConfigurator() override = default;
  SPARSConfigurator(const SPARSConfigurator&) = default;
  SPARSConfigurator& operator=(const SPARSConfigurator&) = default;
  SPARSConfigurator(SPARSConfigurator&&) = default;
  SPARSConfigurator& operator=(SPARSConfigurator&&) = default;

  /** @brief The maximum number of failures before terminating the algorithm */
  int max_failures = 1000;

  /** @brief Dense graph connection distance as a fraction of max. extent */
  double dense_delta_fraction = 0.001;

  /** @brief Sparse Roadmap connection distance as a fraction of max. extent */
  double sparse_delta_fraction = 0.25;

  /** @brief The stretch factor in terms of graph spanners for SPARS to check against */
  double stretch_factor = 3;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

/**
 * @brief Configurator for OMPL's Batch Informed Trees (BIT*)
 * @details Fields are the settings of ompl::geometric::BITstar (OMPL 1.7). Defaults are the OMPL 1.7 member
 * initializers, cited per field as header:line under ompl/geometric/planners/informedtrees/.
 *
 * Not exposed: setStrictQueueOrdering and setDelayRewiringUntilInitialSolution have no effect in OMPL 1.7 (both
 * only log "This option no longer has any effect", BITstar.cpp:1206,1245), setNearestNeighbors is a template, and
 * the ABIT* inflation/truncation settings are protected.
 */
struct BITstarConfigurator : public OMPLPlannerConfigurator
{
  BITstarConfigurator() = default;
  ~BITstarConfigurator() override = default;
  BITstarConfigurator(const BITstarConfigurator&) = default;
  BITstarConfigurator& operator=(const BITstarConfigurator&) = default;
  BITstarConfigurator(BITstarConfigurator&&) = default;
  BITstarConfigurator& operator=(BITstarConfigurator&&) = default;

  /** @brief Rewiring scale factor s, such that r_rrg = s * r_rrg* (bitstar/ImplicitGraph.h:461) */
  double rewire_factor = 1.1;

  /** @brief Average number of allowed failed attempts when sampling (bitstar/ImplicitGraph.h:480) */
  std::size_t average_num_of_allowed_failed_attempts_when_sampling = 2;

  /** @brief Number of samples per batch (BITstar.h:548) */
  unsigned int samples_per_batch = 100;

  /** @brief Use a k-nearest instead of an r-disc connection model (bitstar/ImplicitGraph.h:464) */
  bool use_k_nearest = true;

  /** @brief Prune vertices and samples that cannot improve the current solution (BITstar.h:551) */
  bool pruning = true;

  /** @brief Fractional change in solution cost and problem measure required to prune (BITstar.h:554) */
  double prune_threshold_fraction = 0.05;

  /** @brief Generate samples only when needed; r-disc and path length only (bitstar/ImplicitGraph.h:467) */
  bool just_in_time_sampling = false;

  /** @brief Drop all unconnected samples when pruning (bitstar/ImplicitGraph.h:470) */
  bool drop_samples_on_prune = false;

  /** @brief Return from solve each time the solution improves (BITstar.h:557) */
  bool stop_on_soln_improvement = false;

  /** @brief Consider approximate solutions during the initial search (bitstar/ImplicitGraph.h:476) */
  bool consider_approximate_solutions = false;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

/**
 * @brief Configurator for OMPL's Adaptively Informed Trees (AIT*)
 * @details Fields are the settings of ompl::geometric::AITstar (OMPL 1.7). Defaults are the OMPL 1.7 member
 * initializers, cited per field as header:line under ompl/geometric/planners/informedtrees/.
 */
struct AITstarConfigurator : public OMPLPlannerConfigurator
{
  AITstarConfigurator() = default;
  ~AITstarConfigurator() override = default;
  AITstarConfigurator(const AITstarConfigurator&) = default;
  AITstarConfigurator& operator=(const AITstarConfigurator&) = default;
  AITstarConfigurator(AITstarConfigurator&&) = default;
  AITstarConfigurator& operator=(AITstarConfigurator&&) = default;

  /** @brief Number of samples per batch (AITstar.h:321) */
  std::size_t batch_size = 100;

  /** @brief Rewire factor of the random geometric graph (aitstar/ImplicitGraph.h:182) */
  double rewire_factor = 1.0;

  /** @brief Track approximate solutions (AITstar.h:324) */
  bool track_approximate_solutions = true;

  /** @brief Prune states that cannot improve the current solution (AITstar.h:327) */
  bool enable_pruning = true;

  /** @brief Use a k-nearest instead of an r-disc connection model (aitstar/ImplicitGraph.h:191) */
  bool use_k_nearest = true;

  /** @brief Maximum number of goals sampled from sampleable goal regions (aitstar/ImplicitGraph.h:194) */
  unsigned int max_number_of_goals = 10;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

/**
 * @brief Configurator for OMPL's Effort Informed Trees (EIT*)
 * @details Fields are the settings of ompl::geometric::EITstar (OMPL 1.7). Defaults are the OMPL 1.7 member
 * initializers, cited per field as header:line under ompl/geometric/planners/informedtrees/.
 *
 * Requires collision checking in the state validity checker (CollisionEvaluatorType DISCRETE or LVS_DISCRETE).
 * In OMPL 1.7, EIT* stores the motion validator (EITstar.cpp:57) but never calls it: EITstar::isValid
 * (EITstar.cpp:1272-1279) checks the space's validSegmentCount - 1 interpolated states with
 * SpaceInformation::isValid (EITstar.cpp:1362-1365). With CONTINUOUS or LVS_CONTINUOUS, collision lives only in the
 * motion validator, so EIT* would return paths through obstacles. OMPLMotionPlanner refuses any EIT* (or EIRM*)
 * planner whose motion validator is not exactly a discrete one, with PlannerValidatorIncompatibleError
 * (planner_validator_compatibility.h).
 *
 * Not exposed: enableMultiquery and setStartGoalPruningThreshold are protected (the EIRM* settings).
 */
struct EITstarConfigurator : public OMPLPlannerConfigurator
{
  EITstarConfigurator() = default;
  ~EITstarConfigurator() override = default;
  EITstarConfigurator(const EITstarConfigurator&) = default;
  EITstarConfigurator& operator=(const EITstarConfigurator&) = default;
  EITstarConfigurator(EITstarConfigurator&&) = default;
  EITstarConfigurator& operator=(EITstarConfigurator&&) = default;

  /** @brief Number of samples per batch (EITstar.h:366) */
  unsigned int batch_size = 100;

  /** @brief Initial number of collision checks on the reverse search (EITstar.h:372) */
  std::size_t initial_number_of_sparse_collision_checks = 1;

  /** @brief Radius factor of the random geometric graph (eitstar/RandomGeometricGraph.h:292) */
  double radius_factor = 1.001;

  /** @brief Initial suboptimality factor (EITstar.h:369) */
  double suboptimality_factor = std::numeric_limits<double>::infinity();

  /** @brief Prune states that cannot improve the current solution (eitstar/RandomGeometricGraph.h:270; the getter
   * and setter delegate to the graph, EITstar.cpp:337-345, so EITstar.h:386 is unused) */
  bool enable_pruning = true;

  /** @brief Track approximate solutions (EITstar.h:389) */
  bool track_approximate_solutions = true;

  /** @brief Use a k-nearest instead of an r-disc connection model (eitstar/RandomGeometricGraph.h:276) */
  bool use_k_nearest = true;

  /** @brief Maximum number of goals sampled from sampleable goal regions (eitstar/RandomGeometricGraph.h:279) */
  unsigned int max_number_of_goals = 1;

  /** @brief Create the planner */
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override;

  OMPLPlannerType getType() const override;
};

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_OMPL_PLANNER_CONFIGURATOR_H
