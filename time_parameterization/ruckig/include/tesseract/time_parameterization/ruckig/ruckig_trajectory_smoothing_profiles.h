/**
 * @file ruckig_trajectory_smoothing_profile.h
 * @brief Leveraging Ruckig to smooth trajectory profile
 *
 * @author Levi Armstrong
 * @date May 15, 2025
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
#ifndef TESSERACT_TIME_PARAMETERIZATION_RUCKIG_TRAJECTORY_SMOOTHING_PROFILES_H
#define TESSERACT_TIME_PARAMETERIZATION_RUCKIG_TRAJECTORY_SMOOTHING_PROFILES_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/profile.h>

namespace tesseract::time_parameterization
{
struct RuckigTrajectorySmoothingCompositeProfile : public tesseract::common::Profile
{
  using Ptr = std::shared_ptr<RuckigTrajectorySmoothingCompositeProfile>;
  using ConstPtr = std::shared_ptr<const RuckigTrajectorySmoothingCompositeProfile>;

  RuckigTrajectorySmoothingCompositeProfile();
  RuckigTrajectorySmoothingCompositeProfile(double duration_extension_fraction, double max_duration_extension_factor);

  /**
   * @brief The factor a failing segment's duration is multiplied by before it is checked again
   * @details Must be finite and greater than 1.
   */
  double duration_extension_fraction{ 1.1 };
  /**
   * @brief The largest factor a segment's duration is stretched by. Smoothing fails if a segment fails at it.
   * @details Must be finite and at least 1. At 1 the program is checked and never stretched.
   */
  double max_duration_extension_factor{ 10 };

  /**
   * @brief The factor the velocity limits are scaled by
   * @details Must be greater than 0 and at most 1. Applies to the limits in use, overridden or not. Only stretching
   * brings a waypoint velocity within the scaled limit, so a program with a velocity at the full limit needs this
   * factor to be at least 1 / max_duration_extension_factor.
   */
  double max_velocity_scaling_factor{ 1 };
  /**
   * @brief The factor the acceleration limits are scaled by
   * @details Must be greater than 0 and at most 1. Applies to the limits in use, overridden or not. Jerk limits are
   * never scaled. Only stretching brings a waypoint acceleration within the scaled limit, so a program with an
   * acceleration at the full limit needs this factor to be at least 1 / max_duration_extension_factor^2.
   */
  double max_acceleration_scaling_factor{ 1 };

  /**
   * @brief Write samples of each segment's Ruckig trajectory, at equal parts at most this long, between the waypoints
   * @details A controller interpolating between the samples follows the jerk limit the more closely, the shorter this
   * is against the joints' ramp time, acceleration limit / jerk limit. At or above that ramp time the samples add
   * little. Each segment is split into the fewest equal parts at most this long, so a segment no longer than this gets
   * none, and the spacing varies between half of this and this from segment to segment. Must be finite and not
   * negative. Default: 0, which writes none and leaves the waypoints' states as
   * checked. When set, the joints' position limits (never overridden by this profile) also apply, except for
   * continuous joints: a waypoint beyond them fails, and a segment whose Ruckig trajectory leaves them is stretched
   * like any other failure.
   */
  double upsample_dt{ 0.0 };

  /**
   * @brief Indicate if overriding limits, otherwise manipulator limits will be used.
   * @details The limits used, these or the manipulator's, must meet the conditions below. A joint without a jerk
   * limit (infinite on both sides) must not have a zero acceleration limit on either side, nor an infinite velocity
   * limit and an infinite acceleration limit, each on either side.
   */
  bool override_limits{ false };
  /**
   * @brief The min/max velocities for each joint
   * @details Requires min < 0 < max. Either may be infinite.
   */
  Eigen::MatrixX2d velocity_limits;
  /**
   * @brief The min/max acceleration for each joint
   * @details Requires min <= 0 <= max. Either may be infinite. A zero limit holds the joint at a constant velocity.
   */
  Eigen::MatrixX2d acceleration_limits;
  /**
   * @brief The min/max jerk for each joint
   * @details Requires min <= 0 <= max. A negative max (unset) is rejected. Ruckig applies the tighter side,
   * min(-min, max), in both directions. Zero holds the joint's acceleration constant, and +inf on both sides
   * removes the jerk limit.
   */
  Eigen::MatrixX2d jerk_limits;

  bool operator==(const RuckigTrajectorySmoothingCompositeProfile& rhs) const;
  bool operator!=(const RuckigTrajectorySmoothingCompositeProfile& rhs) const;
};

}  // namespace tesseract::time_parameterization

#endif  // TESSERACT_TIME_PARAMETERIZATION_RUCKIG_TRAJECTORY_SMOOTHING_PROFILES_H
