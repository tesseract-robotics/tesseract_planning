/**
 * @file toppra_parameterization_profiles.h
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
#ifndef TESSERACT_TIME_PARAMETERIZATION_TOPPRA_PARAMETERIZATION_PROFILES_H
#define TESSERACT_TIME_PARAMETERIZATION_TOPPRA_PARAMETERIZATION_PROFILES_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/profile.h>

namespace tesseract::time_parameterization
{
struct ToppraCompositeProfile : public tesseract::common::Profile
{
  using Ptr = std::shared_ptr<ToppraCompositeProfile>;
  using ConstPtr = std::shared_ptr<const ToppraCompositeProfile>;

  ToppraCompositeProfile();

  /** @brief Indicate if overriding limits, otherwise manipulator limits will be used. */
  bool override_limits{ false };

  /** @brief The min/max velocities for each joint */
  Eigen::MatrixX2d velocity_limits;

  /** @brief The min/max acceleration for each joint */
  Eigen::MatrixX2d acceleration_limits;

  /** @brief The max velocity scaling factor passed to the solver. Default: 1.0*/
  double max_velocity_scaling_factor{ 1.0 };

  /** @brief The max acceleration scaling factor passed to the solver. Default: 1.0 */
  double max_acceleration_scaling_factor{ 1.0 };

  /** @brief The max translational speed of the tool center point (m/s). Not enforced unless positive. Default: 0 */
  double max_translational_velocity{ 0.0 };

  /** @brief The max rotational speed of the tool center point (rad/s). Not enforced unless positive. Default: 0 */
  double max_rotational_velocity{ 0.0 };

  /** @brief The max translational acceleration of the tool center point (m/s^2). Not enforced unless positive. */
  double max_translational_acceleration{ 0.0 };

  /** @brief The max rotational acceleration of the tool center point (rad/s^2). Not enforced unless positive. */
  double max_rotational_acceleration{ 0.0 };

  /**
   * @brief The number of sides of the polygon that approximates the acceleration limits of the tool center point
   * from the inside, a multiple of four. A sustained corner and a straight stretch get
   * the full limit; a mixed acceleration loses at most 1 - cos(pi / sides) of it: 7.6% for 8 sides, 1.9% for 16,
   * 0.5% for 32. Doubling the number never slows the motion down. Default: 16
   */
  int cartesian_acceleration_polygon_sides{ 16 };

  /**
   * @brief Limit the joint torques, computed from the rigid-body dynamics of the environment. The links' inertias come
   * from the scene graph, so tools and loads attached to the environment count; payload_* adds a body that is not
   * modelled there. Default: false
   */
  bool limit_torque{ false };

  /** @brief The max torque (Nm) or force (N) of each joint. Empty: the effort limits of the scene graph */
  Eigen::VectorXd torque_limits;

  /** @brief The max torque scaling factor passed to the solver. Default: 1.0 */
  double max_torque_scaling_factor{ 1.0 };

  /** @brief The Coulomb friction of each joint, in the units of the torque limits. Empty: none */
  Eigen::VectorXd coulomb_friction;

  /**
   * @brief The viscous friction of each joint, torque per joint velocity. Empty: none. The solver keeps room for the
   * viscous torque at the velocity limit; the verification uses the actual velocity.
   */
  Eigen::VectorXd viscous_friction;

  /** @brief The mass of a payload carried by the tool center point frame (kg). None unless positive. Default: 0 */
  double payload_mass{ 0.0 };

  /** @brief The centre of mass of the payload, in the tool center point frame (m) */
  Eigen::Vector3d payload_center_of_mass{ Eigen::Vector3d::Zero() };

  /** @brief The rotational inertia of the payload about its centre of mass, in the tool center point frame (kg m^2) */
  Eigen::Matrix3d payload_inertia{ Eigen::Matrix3d::Zero() };

  /**
   * @brief The largest distance the interpolating spline may stray from the straight segments between the waypoints,
   * as the largest joint difference (rad). Beyond it the parameterization fails. Default: 0.01
   */
  double max_path_deviation{ 0.01 };

  /**
   * @brief The largest step between grid points at which the limits are enforced, in joint-space path length (rad).
   * Every waypoint is a grid point. Default: 0.01
   */
  double max_grid_step{ 0.01 };

  /** @brief At least one joint must change by greater than this amount for the point to be added. Default: 1e-6 */
  double min_angle_change{ 1e-6 };

  /**
   * @brief How far any limit may be used along the motion, as a fraction above the limit. The limits are checked
   * at and between the grid points; where one is used beyond 1 + limit_tolerance it is tightened there and the
   * problem is solved again. Default: 1e-3
   */
  double limit_tolerance{ 1e-3 };

  /**
   * @brief The number of positions between two neighbouring grid points at which the limits are checked, evenly
   * spaced. Both grid points are always checked. Where a limit comes within 5 % of its value, its maximum between
   * the neighbouring samples is then located, so a peak between samples is not missed. Default: 3
   */
  int verification_samples{ 3 };

  /** @brief How often the limits may be tightened and the problem solved again. Default: 10 */
  int max_tightening_rounds{ 10 };

  /**
   * @brief Return the trajectory even if a limit is still used beyond the tolerance after the last round. The excess
   * is logged and reported. Default: false
   */
  bool allow_best_effort{ false };

  bool operator==(const ToppraCompositeProfile& rhs) const;
  bool operator!=(const ToppraCompositeProfile& rhs) const;
};

/**
 * @brief Limits on the motion of the tool center point for a single move, overriding those of the composite profile
 * @details A move's limits apply on the stretch of path that leads to its waypoint. A value that is not positive
 * leaves the limit of the composite profile in place; infinity lifts it for this move.
 */
struct ToppraMoveProfile : public tesseract::common::Profile
{
  using Ptr = std::shared_ptr<ToppraMoveProfile>;
  using ConstPtr = std::shared_ptr<const ToppraMoveProfile>;

  ToppraMoveProfile();

  /** @brief The max translational speed of the tool center point (m/s) */
  double max_translational_velocity{ 0.0 };

  /** @brief The max rotational speed of the tool center point (rad/s) */
  double max_rotational_velocity{ 0.0 };

  /** @brief The max translational acceleration of the tool center point (m/s^2) */
  double max_translational_acceleration{ 0.0 };

  /** @brief The max rotational acceleration of the tool center point (rad/s^2) */
  double max_rotational_acceleration{ 0.0 };

  bool operator==(const ToppraMoveProfile& rhs) const;
  bool operator!=(const ToppraMoveProfile& rhs) const;
};

}  // namespace tesseract::time_parameterization

#endif  // TESSERACT_TIME_PARAMETERIZATION_TOPPRA_PARAMETERIZATION_PROFILES_H
