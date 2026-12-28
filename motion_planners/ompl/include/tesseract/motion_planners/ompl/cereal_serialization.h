#ifndef TESSERACT_MOTION_PLANNERS_OMPL_CEREAL_SERIALIZATION_H
#define TESSERACT_MOTION_PLANNERS_OMPL_CEREAL_SERIALIZATION_H

#include <tesseract/motion_planners/ompl/ompl_solver_config.h>
#include <tesseract/motion_planners/ompl/ompl_planner_configurator.h>
#include <tesseract/motion_planners/ompl/profile/ompl_profile.h>
#include <tesseract/motion_planners/ompl/profile/ompl_real_vector_move_profile.h>

#include <tesseract/common/cereal_serialization.h>
#include <tesseract/collision/cereal_serialization.h>

#include <cereal/cereal.hpp>
#include <cereal/types/optional.hpp>
#include <cereal/types/polymorphic.hpp>

namespace tesseract::motion_planners
{
template <class Archive>
void serialize(Archive& /*ar*/, OMPLPlannerConfigurator& /*obj*/)
{
}

template <class Archive>
void serialize(Archive& ar, SBLConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("range", obj.range));
}

template <class Archive>
void serialize(Archive& ar, ESTConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("range", obj.range));
  ar(cereal::make_nvp("goal_bias", obj.goal_bias));
}

template <class Archive>
void serialize(Archive& ar, LBKPIECE1Configurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("range", obj.range));
  ar(cereal::make_nvp("border_fraction", obj.border_fraction));
  ar(cereal::make_nvp("min_valid_path_fraction", obj.min_valid_path_fraction));
}

template <class Archive>
void serialize(Archive& ar, BKPIECE1Configurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("range", obj.range));
  ar(cereal::make_nvp("border_fraction", obj.border_fraction));
  ar(cereal::make_nvp("failed_expansion_score_factor", obj.failed_expansion_score_factor));
  ar(cereal::make_nvp("min_valid_path_fraction", obj.min_valid_path_fraction));
}

template <class Archive>
void serialize(Archive& ar, KPIECE1Configurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("range", obj.range));
  ar(cereal::make_nvp("goal_bias", obj.goal_bias));
  ar(cereal::make_nvp("border_fraction", obj.border_fraction));
  ar(cereal::make_nvp("failed_expansion_score_factor", obj.failed_expansion_score_factor));
  ar(cereal::make_nvp("min_valid_path_fraction", obj.min_valid_path_fraction));
}

template <class Archive>
void serialize(Archive& ar, BiTRRTConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("range", obj.range));
  ar(cereal::make_nvp("temp_change_factor", obj.temp_change_factor));
  ar(cereal::make_nvp("cost_threshold", obj.cost_threshold));
  ar(cereal::make_nvp("init_temperature", obj.init_temperature));
  ar(cereal::make_nvp("frontier_threshold", obj.frontier_threshold));
  ar(cereal::make_nvp("frontier_node_ratio", obj.frontier_node_ratio));
}

template <class Archive>
void serialize(Archive& ar, RRTConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("range", obj.range));
  ar(cereal::make_nvp("goal_bias", obj.goal_bias));
}

template <class Archive>
void serialize(Archive& ar, RRTConnectConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("range", obj.range));
}

template <class Archive>
void serialize(Archive& ar, RRTstarConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("range", obj.range));
  ar(cereal::make_nvp("goal_bias", obj.goal_bias));
  ar(cereal::make_nvp("delay_collision_checking", obj.delay_collision_checking));
}

template <class Archive>
void serialize(Archive& ar, TRRTConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("range", obj.range));
  ar(cereal::make_nvp("goal_bias", obj.goal_bias));
  ar(cereal::make_nvp("temp_change_factor", obj.temp_change_factor));
  ar(cereal::make_nvp("init_temperature", obj.init_temperature));
  ar(cereal::make_nvp("frontier_threshold", obj.frontier_threshold));
  ar(cereal::make_nvp("frontier_node_ratio", obj.frontier_node_ratio));
}

template <class Archive>
void serialize(Archive& ar, PRMConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("max_nearest_neighbors", obj.max_nearest_neighbors));
}

template <class Archive>
void serialize(Archive& ar, PRMstarConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
}

template <class Archive>
void serialize(Archive& ar, LazyPRMstarConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
}

template <class Archive>
void serialize(Archive& ar, SPARSConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("max_failures", obj.max_failures));
  ar(cereal::make_nvp("dense_delta_fraction", obj.dense_delta_fraction));
  ar(cereal::make_nvp("sparse_delta_fraction", obj.sparse_delta_fraction));
  ar(cereal::make_nvp("stretch_factor", obj.stretch_factor));
}

template <class Archive>
void serialize(Archive& ar, OMPLCostConvergence& obj)
{
  ar(cereal::make_nvp("solutions_window", obj.solutions_window));
  ar(cereal::make_nvp("epsilon", obj.epsilon));
}

template <class Archive>
void serialize(Archive& ar, BITstarConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("rewire_factor", obj.rewire_factor));
  ar(cereal::make_nvp("average_num_of_allowed_failed_attempts_when_sampling",
                      obj.average_num_of_allowed_failed_attempts_when_sampling));
  ar(cereal::make_nvp("samples_per_batch", obj.samples_per_batch));
  ar(cereal::make_nvp("use_k_nearest", obj.use_k_nearest));
  ar(cereal::make_nvp("pruning", obj.pruning));
  ar(cereal::make_nvp("prune_threshold_fraction", obj.prune_threshold_fraction));
  ar(cereal::make_nvp("just_in_time_sampling", obj.just_in_time_sampling));
  ar(cereal::make_nvp("drop_samples_on_prune", obj.drop_samples_on_prune));
  ar(cereal::make_nvp("stop_on_soln_improvement", obj.stop_on_soln_improvement));
  ar(cereal::make_nvp("consider_approximate_solutions", obj.consider_approximate_solutions));
}

template <class Archive>
void serialize(Archive& ar, AITstarConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("batch_size", obj.batch_size));
  ar(cereal::make_nvp("rewire_factor", obj.rewire_factor));
  ar(cereal::make_nvp("track_approximate_solutions", obj.track_approximate_solutions));
  ar(cereal::make_nvp("enable_pruning", obj.enable_pruning));
  ar(cereal::make_nvp("use_k_nearest", obj.use_k_nearest));
  ar(cereal::make_nvp("max_number_of_goals", obj.max_number_of_goals));
}

template <class Archive>
void serialize(Archive& ar, EITstarConfigurator& obj)
{
  ar(cereal::base_class<OMPLPlannerConfigurator>(&obj));
  ar(cereal::make_nvp("batch_size", obj.batch_size));
  ar(cereal::make_nvp("initial_number_of_sparse_collision_checks", obj.initial_number_of_sparse_collision_checks));
  ar(cereal::make_nvp("radius_factor", obj.radius_factor));
  ar(cereal::make_nvp("suboptimality_factor", obj.suboptimality_factor));
  ar(cereal::make_nvp("enable_pruning", obj.enable_pruning));
  ar(cereal::make_nvp("track_approximate_solutions", obj.track_approximate_solutions));
  ar(cereal::make_nvp("use_k_nearest", obj.use_k_nearest));
  ar(cereal::make_nvp("max_number_of_goals", obj.max_number_of_goals));
}

template <class Archive>
void serialize(Archive& ar, OMPLSolverConfig& obj)
{
  ar(cereal::make_nvp("planning_time", obj.planning_time));
  ar(cereal::make_nvp("max_solutions", obj.max_solutions));
  ar(cereal::make_nvp("simplify", obj.simplify));
  ar(cereal::make_nvp("simplify_time", obj.simplify_time));
  ar(cereal::make_nvp("optimize", obj.optimize));
  ar(cereal::make_nvp("planners", obj.planners));
  ar(cereal::make_nvp("cost_threshold", obj.cost_threshold));
  ar(cereal::make_nvp("cost_convergence", obj.cost_convergence));
}

template <class Archive>
void serialize(Archive& ar, OMPLMoveProfile& obj)
{
  ar(cereal::base_class<tesseract::common::Profile>(&obj));
}

template <class Archive>
void serialize(Archive& ar, OMPLRealVectorMoveProfile& obj)
{
  ar(cereal::base_class<OMPLMoveProfile>(&obj));
  ar(cereal::make_nvp("solver_config", obj.solver_config));
  ar(cereal::make_nvp("contact_manager_config", obj.contact_manager_config));
  ar(cereal::make_nvp("collision_check_config", obj.collision_check_config));
}
}  // namespace tesseract::motion_planners

// On Windows and macOS the cereal polymorphic-type registration must be in the header,
// for other platforms registration is in the cpp.
#if defined(_WIN32) || defined(__APPLE__)
#include <tesseract/motion_planners/ompl/cereal_serialization_impl.hpp>
#else
CEREAL_FORCE_DYNAMIC_INIT(tesseract_motion_planners_ompl_cereal)
#endif

#endif  // TESSERACT_MOTION_PLANNERS_OMPL_CEREAL_SERIALIZATION_H
