/**
 * @file toppra_parameterization_profiles.cpp
 * @brief Profiles for the toppra time parameterization
 *
 * @author Jelle Feringa
 * @date December 5, 2026
 *
 * @copyright Copyright (c) 2026, Jelle Feringa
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
#include <tesseract/time_parameterization/toppra/toppra_parameterization_profiles.h>
#include <tesseract/common/utils.h>

namespace tesseract::time_parameterization
{
ToppraCompositeProfile::ToppraCompositeProfile() : Profile(createKey<ToppraCompositeProfile>()) {}

bool ToppraCompositeProfile::operator==(const ToppraCompositeProfile& rhs) const
{
  static auto max_diff = static_cast<double>(std::numeric_limits<float>::epsilon());

  bool equal = true;
  equal &= (override_limits == rhs.override_limits);
  equal &= tesseract::common::almostEqualRelativeAndAbs(velocity_limits.col(0), rhs.velocity_limits.col(0), max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(velocity_limits.col(1), rhs.velocity_limits.col(1), max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      acceleration_limits.col(0), rhs.acceleration_limits.col(0), max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      acceleration_limits.col(1), rhs.acceleration_limits.col(1), max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      max_velocity_scaling_factor, rhs.max_velocity_scaling_factor, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      max_acceleration_scaling_factor, rhs.max_acceleration_scaling_factor, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      max_translational_velocity, rhs.max_translational_velocity, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(max_rotational_velocity, rhs.max_rotational_velocity, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      max_translational_acceleration, rhs.max_translational_acceleration, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      max_rotational_acceleration, rhs.max_rotational_acceleration, max_diff);
  equal &= (cartesian_acceleration_polygon_sides == rhs.cartesian_acceleration_polygon_sides);
  equal &= (limit_torque == rhs.limit_torque);
  equal &= tesseract::common::almostEqualRelativeAndAbs(torque_limits, rhs.torque_limits, max_diff);
  equal &=
      tesseract::common::almostEqualRelativeAndAbs(max_torque_scaling_factor, rhs.max_torque_scaling_factor, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(coulomb_friction, rhs.coulomb_friction, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(viscous_friction, rhs.viscous_friction, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(payload_mass, rhs.payload_mass, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(payload_center_of_mass, rhs.payload_center_of_mass, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      payload_inertia.reshaped(), rhs.payload_inertia.reshaped(), max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(max_path_deviation, rhs.max_path_deviation, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(max_grid_step, rhs.max_grid_step, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(min_angle_change, rhs.min_angle_change, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(limit_tolerance, rhs.limit_tolerance, max_diff);
  equal &= (verification_samples == rhs.verification_samples);
  equal &= (max_tightening_rounds == rhs.max_tightening_rounds);
  equal &= (allow_best_effort == rhs.allow_best_effort);
  return equal;
}

bool ToppraCompositeProfile::operator!=(const ToppraCompositeProfile& rhs) const { return !operator==(rhs); }

ToppraMoveProfile::ToppraMoveProfile() : Profile(createKey<ToppraMoveProfile>()) {}

bool ToppraMoveProfile::operator==(const ToppraMoveProfile& rhs) const
{
  // Compared exactly: infinity is a meaningful value here
  bool equal = true;
  equal &= (max_translational_velocity == rhs.max_translational_velocity);
  equal &= (max_rotational_velocity == rhs.max_rotational_velocity);
  equal &= (max_translational_acceleration == rhs.max_translational_acceleration);
  equal &= (max_rotational_acceleration == rhs.max_rotational_acceleration);
  return equal;
}

bool ToppraMoveProfile::operator!=(const ToppraMoveProfile& rhs) const { return !operator==(rhs); }

}  // namespace tesseract::time_parameterization
