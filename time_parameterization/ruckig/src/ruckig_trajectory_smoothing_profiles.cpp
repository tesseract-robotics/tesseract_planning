/**
 * @file iterative_spline_parameterization_profile.cpp
 * @brief Iterative Spline Parameterization Profile
 *
 * @copyright Copyright (c) 2025, Southwest Research Institute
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

#include <tesseract/time_parameterization/ruckig/ruckig_trajectory_smoothing_profiles.h>
#include <tesseract/common/utils.h>

namespace tesseract::time_parameterization
{
RuckigTrajectorySmoothingCompositeProfile::RuckigTrajectorySmoothingCompositeProfile()
  : Profile(createKey<RuckigTrajectorySmoothingCompositeProfile>())
{
}
RuckigTrajectorySmoothingCompositeProfile::RuckigTrajectorySmoothingCompositeProfile(
    double duration_extension_fraction,
    double max_duration_extension_factor)
  : Profile(createKey<RuckigTrajectorySmoothingCompositeProfile>())
  , duration_extension_fraction(duration_extension_fraction)
  , max_duration_extension_factor(max_duration_extension_factor)
{
}

bool RuckigTrajectorySmoothingCompositeProfile::operator==(const RuckigTrajectorySmoothingCompositeProfile& rhs) const
{
  static auto max_diff = static_cast<double>(std::numeric_limits<float>::epsilon());

  bool equal = true;
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      duration_extension_fraction, rhs.duration_extension_fraction, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      max_duration_extension_factor, rhs.max_duration_extension_factor, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      max_velocity_scaling_factor, rhs.max_velocity_scaling_factor, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      max_acceleration_scaling_factor, rhs.max_acceleration_scaling_factor, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(max_jerk_scaling_factor, rhs.max_jerk_scaling_factor, max_diff);
  // Compared exactly, since a tolerance would make a small value equal to 0, which writes no samples
  equal &= (upsample_dt == rhs.upsample_dt);
  equal &= (override_limits == rhs.override_limits);
  equal &= tesseract::common::almostEqualRelativeAndAbs(velocity_limits.col(0), rhs.velocity_limits.col(0), max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(velocity_limits.col(1), rhs.velocity_limits.col(1), max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      acceleration_limits.col(0), rhs.acceleration_limits.col(0), max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      acceleration_limits.col(1), rhs.acceleration_limits.col(1), max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(jerk_limits.col(0), rhs.jerk_limits.col(0), max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(jerk_limits.col(1), rhs.jerk_limits.col(1), max_diff);
  return equal;
}

bool RuckigTrajectorySmoothingCompositeProfile::operator!=(const RuckigTrajectorySmoothingCompositeProfile& rhs) const
{
  return !operator==(rhs);
}

RuckigTrajectorySmoothingMoveProfile::RuckigTrajectorySmoothingMoveProfile()
  : Profile(createKey<RuckigTrajectorySmoothingMoveProfile>())
{
}

RuckigTrajectorySmoothingMoveProfile::RuckigTrajectorySmoothingMoveProfile(double max_velocity_scaling_factor,
                                                                           double max_acceleration_scaling_factor,
                                                                           double max_jerk_scaling_factor)
  : Profile(createKey<RuckigTrajectorySmoothingMoveProfile>())
  , max_velocity_scaling_factor(max_velocity_scaling_factor)
  , max_acceleration_scaling_factor(max_acceleration_scaling_factor)
  , max_jerk_scaling_factor(max_jerk_scaling_factor)
{
}

bool RuckigTrajectorySmoothingMoveProfile::operator==(const RuckigTrajectorySmoothingMoveProfile& rhs) const
{
  static auto max_diff = static_cast<double>(std::numeric_limits<float>::epsilon());

  bool equal = true;
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      max_velocity_scaling_factor, rhs.max_velocity_scaling_factor, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(
      max_acceleration_scaling_factor, rhs.max_acceleration_scaling_factor, max_diff);
  equal &= tesseract::common::almostEqualRelativeAndAbs(max_jerk_scaling_factor, rhs.max_jerk_scaling_factor, max_diff);
  return equal;
}

bool RuckigTrajectorySmoothingMoveProfile::operator!=(const RuckigTrajectorySmoothingMoveProfile& rhs) const
{
  return !operator==(rhs);
}

}  // namespace tesseract::time_parameterization
