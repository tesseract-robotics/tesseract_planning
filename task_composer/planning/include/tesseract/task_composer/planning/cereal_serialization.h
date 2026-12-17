#ifndef TESSERACT_TASK_COMPOSER_PLANNING_CEREAL_SERIALIZATION_H
#define TESSERACT_TASK_COMPOSER_PLANNING_CEREAL_SERIALIZATION_H

#include <tesseract/task_composer/planning/profiles/blend_path_profile.h>
#include <tesseract/task_composer/planning/profiles/contact_check_profile.h>
#include <tesseract/task_composer/planning/profiles/fix_state_bounds_profile.h>
#include <tesseract/task_composer/planning/profiles/fix_state_collision_profile.h>
#include <tesseract/task_composer/planning/profiles/kinematic_limits_check_profile.h>
#include <tesseract/task_composer/planning/profiles/min_length_profile.h>
#include <tesseract/task_composer/planning/profiles/profile_switch_profile.h>
#include <tesseract/task_composer/planning/profiles/upsample_trajectory_profile.h>

#include <tesseract/common/cereal_serialization.h>
#include <tesseract/collision/cereal_serialization.h>
#include <tesseract/environment/cereal_serialization.h>
#include <tesseract/motion_planners/trajopt/cereal_serialization.h>

#include <cereal/cereal.hpp>
#include <cereal/types/polymorphic.hpp>

namespace tesseract::task_composer
{
template <class Archive>
void serialize(Archive& ar, BlendPathProfile& obj)
{
  ar(cereal::base_class<tesseract::common::Profile>(&obj));
  ar(cereal::make_nvp("radius", obj.radius));
  ar(cereal::make_nvp("max_step", obj.blend_options.max_step));
  ar(cereal::make_nvp("min_samples", obj.blend_options.min_samples));
  ar(cereal::make_nvp("min_corner_spacing", obj.blend_options.min_corner_spacing));
  ar(cereal::make_nvp("reduction_factor", obj.ladder_options.reduction_factor));
  ar(cereal::make_nvp("minimum_radius", obj.ladder_options.minimum_radius));
}

template <class Archive>
void serialize(Archive& ar, ContactCheckProfile& obj)
{
  ar(cereal::base_class<tesseract::common::Profile>(&obj));
  ar(cereal::make_nvp("contact_manager_config", obj.contact_manager_config));
  ar(cereal::make_nvp("collision_check_config", obj.collision_check_config));
  ar(cereal::make_nvp("margin_relaxation", obj.margin_relaxation));
}

template <class Archive>
void serialize(Archive& ar, FixStateBoundsProfile& obj)
{
  ar(cereal::base_class<tesseract::common::Profile>(&obj));
  ar(cereal::make_nvp("mode", obj.mode));
  ar(cereal::make_nvp("max_deviation_global", obj.max_deviation_global));
  ar(cereal::make_nvp("upper_bounds_reduction", obj.upper_bounds_reduction));
  ar(cereal::make_nvp("lower_bounds_reduction", obj.lower_bounds_reduction));
}

template <class Archive>
void serialize(Archive& ar, FixStateCollisionProfile& obj)
{
  ar(cereal::base_class<tesseract::common::Profile>(&obj));
  ar(cereal::make_nvp("mode", obj.mode));
  ar(cereal::make_nvp("correction_workflow", obj.correction_workflow));
  ar(cereal::make_nvp("jiggle_factor", obj.jiggle_factor));
  ar(cereal::make_nvp("contact_manager_config", obj.contact_manager_config));
  ar(cereal::make_nvp("collision_check_config", obj.collision_check_config));
  ar(cereal::make_nvp("sampling_attempts", obj.sampling_attempts));
  ar(cereal::make_nvp("trajopt_joint_constraint_config", obj.trajopt_joint_constraint_config));
  ar(cereal::make_nvp("trajopt_joint_cost_config", obj.trajopt_joint_cost_config));
  ar(cereal::make_nvp("collision_constraint_coeff", obj.collision_constraint_coeff));
  ar(cereal::make_nvp("collision_cost_coeff", obj.collision_cost_coeff));
  ar(cereal::make_nvp("opt_params", obj.opt_params));
  ar(cereal::make_nvp("osqp_settings", obj.osqp_settings));
  ar(cereal::make_nvp("update_workspace", obj.update_workspace));
}

template <class Archive>
void serialize(Archive& ar, KinematicLimitsCheckProfile& obj)
{
  ar(cereal::base_class<tesseract::common::Profile>(&obj));
  ar(cereal::make_nvp("check_position", obj.check_position));
  ar(cereal::make_nvp("check_velocity", obj.check_velocity));
  ar(cereal::make_nvp("check_acceleration", obj.check_acceleration));
}

template <class Archive>
void serialize(Archive& ar, MinLengthProfile& obj)
{
  ar(cereal::base_class<tesseract::common::Profile>(&obj));
  ar(cereal::make_nvp("min_length", obj.min_length));
}

template <class Archive>
void serialize(Archive& ar, ProfileSwitchProfile& obj)
{
  ar(cereal::base_class<tesseract::common::Profile>(&obj));
  ar(cereal::make_nvp("return_value", obj.return_value));
}

template <class Archive>
void serialize(Archive& ar, UpsampleTrajectoryProfile& obj)
{
  ar(cereal::base_class<tesseract::common::Profile>(&obj));
  ar(cereal::make_nvp("longest_valid_segment_length", obj.longest_valid_segment_length));
}

}  // namespace tesseract::task_composer

// On Windows and macOS the cereal polymorphic-type registration must be in the header,
// for other platforms registration is in the cpp.
#if defined(_WIN32) || defined(__APPLE__)
#include <tesseract/task_composer/planning/cereal_serialization_impl.hpp>
#else
CEREAL_FORCE_DYNAMIC_INIT(tesseract_task_composer_planning_cereal)
#endif

#endif  // TESSERACT_TASK_COMPOSER_PLANNING_CEREAL_SERIALIZATION_H
