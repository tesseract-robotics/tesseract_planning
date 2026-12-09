#ifndef TESSERACT_TIME_PARAMETERIZATION_TOPPRA_CEREAL_SERIALIZATION_H
#define TESSERACT_TIME_PARAMETERIZATION_TOPPRA_CEREAL_SERIALIZATION_H

#include <tesseract/time_parameterization/toppra/toppra_parameterization_profiles.h>
#include <tesseract/common/cereal_serialization.h>

#include <cereal/cereal.hpp>
#include <cereal/types/polymorphic.hpp>

namespace tesseract::time_parameterization
{
template <class Archive>
void serialize(Archive& ar, ToppraCompositeProfile& obj)
{
  ar(cereal::base_class<tesseract::common::Profile>(&obj));
  ar(cereal::make_nvp("override_limits", obj.override_limits));
  ar(cereal::make_nvp("velocity_limits", obj.velocity_limits));
  ar(cereal::make_nvp("acceleration_limits", obj.acceleration_limits));
  ar(cereal::make_nvp("jerk_limits", obj.jerk_limits));
  ar(cereal::make_nvp("max_velocity_scaling_factor", obj.max_velocity_scaling_factor));
  ar(cereal::make_nvp("max_acceleration_scaling_factor", obj.max_acceleration_scaling_factor));
  ar(cereal::make_nvp("max_jerk_scaling_factor", obj.max_jerk_scaling_factor));
  ar(cereal::make_nvp("jerk_binding_ratio", obj.jerk_binding_ratio));
  ar(cereal::make_nvp("max_sqp_rounds", obj.max_sqp_rounds));
  ar(cereal::make_nvp("max_translational_velocity", obj.max_translational_velocity));
  ar(cereal::make_nvp("max_rotational_velocity", obj.max_rotational_velocity));
  ar(cereal::make_nvp("max_translational_acceleration", obj.max_translational_acceleration));
  ar(cereal::make_nvp("max_rotational_acceleration", obj.max_rotational_acceleration));
  ar(cereal::make_nvp("cartesian_acceleration_polygon_sides", obj.cartesian_acceleration_polygon_sides));
  ar(cereal::make_nvp("max_path_deviation", obj.max_path_deviation));
  ar(cereal::make_nvp("max_grid_step", obj.max_grid_step));
  ar(cereal::make_nvp("min_angle_change", obj.min_angle_change));
  ar(cereal::make_nvp("limit_tolerance", obj.limit_tolerance));
  ar(cereal::make_nvp("verification_samples", obj.verification_samples));
  ar(cereal::make_nvp("max_tightening_rounds", obj.max_tightening_rounds));
  ar(cereal::make_nvp("allow_best_effort", obj.allow_best_effort));
}

template <class Archive>
void serialize(Archive& ar, ToppraMoveProfile& obj)
{
  ar(cereal::base_class<tesseract::common::Profile>(&obj));
  ar(cereal::make_nvp("max_translational_velocity", obj.max_translational_velocity));
  ar(cereal::make_nvp("max_rotational_velocity", obj.max_rotational_velocity));
  ar(cereal::make_nvp("max_translational_acceleration", obj.max_translational_acceleration));
  ar(cereal::make_nvp("max_rotational_acceleration", obj.max_rotational_acceleration));
}

}  // namespace tesseract::time_parameterization

#if defined(_WIN32) || defined(__APPLE__)
#include <tesseract/time_parameterization/toppra/cereal_serialization_impl.hpp>
#else
CEREAL_FORCE_DYNAMIC_INIT(tesseract_time_parameterization_toppra_cereal)
#endif

#endif  // TESSERACT_TIME_PARAMETERIZATION_TOPPRA_CEREAL_SERIALIZATION_H
