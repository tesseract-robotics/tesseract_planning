/**
 * @file toppra_parameterization.cpp
 * @brief Time-optimal path parameterization along the given waypoints, under joint and TCP speed limits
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <toppra/algorithm/toppra.hpp>
#include <toppra/constraint/cartesian_velocity_norm.hpp>
#include <toppra/constraint/linear_joint_acceleration.hpp>
#include <toppra/constraint/linear_joint_velocity.hpp>
#include <toppra/geometric_path.hpp>
#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/toppra/toppra_parameterization.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization_profiles.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>

#include <tesseract/common/interpolators.h>
#include <tesseract/common/kinematic_limits.h>
#include <tesseract/common/logging.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/environment/environment.h>

namespace tesseract::time_parameterization
{
namespace
{
/** @brief The waypoints interpolated per joint by a cubic spline over their cumulative joint-space chord length */
class SplinePath : public toppra::GeometricPath
{
public:
  SplinePath(const std::vector<Eigen::VectorXd>& points, Eigen::VectorXd abscissae)
    : toppra::GeometricPath(static_cast<int>(points.front().size())), abscissae_(std::move(abscissae))
  {
    const auto num_points = static_cast<Eigen::Index>(points.size());
    Eigen::VectorXd values(num_points);
    splines_.reserve(static_cast<std::size_t>(dof()));
    for (Eigen::Index j = 0; j < dof(); ++j)
    {
      for (Eigen::Index i = 0; i < num_points; ++i)
        values[i] = points[static_cast<std::size_t>(i)][j];
      splines_.emplace_back(abscissae_, values);
    }
  }

  toppra::Vector eval_single(toppra::value_type s, int order = 0) const override
  {
    toppra::Vector result(dof());
    for (Eigen::Index j = 0; j < dof(); ++j)
      result[j] = splines_[static_cast<std::size_t>(j)].derivative(s, order);
    return result;
  }

  toppra::Bound pathInterval() const override
  {
    toppra::Bound interval;
    interval << abscissae_[0], abscissae_[abscissae_.size() - 1];
    return interval;
  }

  /** @brief The largest joint difference between the spline and the straight segments between the waypoints */
  double maxDeviationFromPolyline(const std::vector<Eigen::VectorXd>& points) const
  {
    double deviation = 0;
    for (std::size_t i = 0; i + 1 < points.size(); ++i)
    {
      const double s0 = abscissae_[static_cast<Eigen::Index>(i)];
      const double s1 = abscissae_[static_cast<Eigen::Index>(i) + 1];
      for (const double fraction : { 0.25, 0.5, 0.75 })
      {
        const Eigen::VectorXd on_segment = (1.0 - fraction) * points[i] + fraction * points[i + 1];
        const Eigen::VectorXd on_spline = eval_single(s0 + (fraction * (s1 - s0)));
        deviation = std::max(deviation, (on_spline - on_segment).cwiseAbs().maxCoeff());
      }
    }
    return deviation;
  }

private:
  Eigen::VectorXd abscissae_;
  std::vector<tesseract::common::SplineFunction> splines_;
};

/** @brief Limits the translational or the rotational speed of the tool center point */
class TcpVelocityNorm : public toppra::constraint::CartesianVelocityNorm
{
public:
  TcpVelocityNorm(std::shared_ptr<const tesseract::kinematics::JointGroup> joint_group,
                  tesseract::common::LinkId tcp_frame,
                  Eigen::Vector3d tcp_point,
                  const toppra::Matrix& selection,
                  double limit)
    : toppra::constraint::CartesianVelocityNorm(selection, limit * limit)
    , joint_group_(std::move(joint_group))
    , tcp_frame_(std::move(tcp_frame))
    , tcp_point_(std::move(tcp_point))
  {
  }

protected:
  void computeVelocity(const toppra::Vector& q, const toppra::Vector& qdot, toppra::Vector& v) override
  {
    v = joint_group_->calcJacobian(q, tcp_frame_, tcp_point_) * qdot;
  }

private:
  std::shared_ptr<const tesseract::kinematics::JointGroup> joint_group_;
  tesseract::common::LinkId tcp_frame_;
  Eigen::Vector3d tcp_point_;
};

/** @brief Selects the translational (first three) or the rotational (last three) components of a twist */
toppra::Matrix twistSelection(bool translational)
{
  toppra::Matrix selection = toppra::Matrix::Zero(6, 6);
  const Eigen::Index offset = translational ? 0 : 3;
  selection.block<3, 3>(offset, offset).setIdentity();
  return selection;
}

/** @brief The grid at which the limits are enforced: every waypoint, with the segments between them subdivided */
toppra::Vector createGrid(const Eigen::VectorXd& abscissae, double max_step, std::vector<Eigen::Index>& waypoint_index)
{
  // The algorithm needs a few intervals to work with, however short the path
  constexpr Eigen::Index MIN_INTERVALS = 25;
  const double length = abscissae[abscissae.size() - 1] - abscissae[0];
  const double step = std::min(max_step, length / static_cast<double>(MIN_INTERVALS));

  std::vector<double> grid;
  waypoint_index.clear();
  for (Eigen::Index i = 0; i + 1 < abscissae.size(); ++i)
  {
    waypoint_index.push_back(static_cast<Eigen::Index>(grid.size()));
    const double s0 = abscissae[i];
    const double s1 = abscissae[i + 1];
    // The tolerance keeps a segment of exactly one step from being split by round-off
    const auto intervals = static_cast<Eigen::Index>(std::max(1.0, std::ceil(((s1 - s0) / step) - 1e-9)));
    for (Eigen::Index k = 0; k < intervals; ++k)
      grid.push_back(s0 + ((s1 - s0) * static_cast<double>(k) / static_cast<double>(intervals)));
  }
  waypoint_index.push_back(static_cast<Eigen::Index>(grid.size()));
  grid.push_back(abscissae[abscissae.size() - 1]);

  return Eigen::Map<const Eigen::VectorXd>(grid.data(), static_cast<Eigen::Index>(grid.size()));
}
}  // namespace

ToppraParameterization::ToppraParameterization(std::string name) : TimeParameterization(std::move(name)) {}

bool ToppraParameterization::compute(tesseract::command_language::CompositeInstruction& composite_instruction,
                                     const tesseract::environment::Environment& env,
                                     const tesseract::common::ProfileDictionary& profiles) const
{
  auto flattened = composite_instruction.flatten(tesseract::command_language::moveFilter);
  if (flattened.empty())
    return true;

  const tesseract::common::ManipulatorInfo manip_info = composite_instruction.getManipulatorInfo();
  auto jg = env.getJointGroup(manip_info.manipulator);
  const tesseract::common::KinematicLimits limits = jg->getLimits();
  Eigen::MatrixX2d velocity_limits{ limits.velocity_limits };
  Eigen::MatrixX2d acceleration_limits{ limits.acceleration_limits };

  auto ci_profile = profiles.getProfile<ToppraCompositeProfile>(
      name_, composite_instruction.getProfile(name_), std::make_shared<ToppraCompositeProfile>());

  if (!ci_profile)
    throw std::runtime_error("ToppraParameterization: Invalid composite profile");

  if (ci_profile->override_limits)
  {
    velocity_limits = ci_profile->velocity_limits;
    acceleration_limits = ci_profile->acceleration_limits;
  }

  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (!((ci_profile->max_velocity_scaling_factor > 0.0) && (ci_profile->max_velocity_scaling_factor <= 1.0)))
    throw std::runtime_error("ToppraParameterization, velocity scale factor must be in (0, 1]!");

  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (!((ci_profile->max_acceleration_scaling_factor > 0.0) && (ci_profile->max_acceleration_scaling_factor <= 1.0)))
    throw std::runtime_error("ToppraParameterization, acceleration scale factor must be in (0, 1]!");

  if (!(ci_profile->max_grid_step > 0.0))
    throw std::runtime_error("ToppraParameterization, max grid step must be greater than zero!");

  const Eigen::Index num_joints = jg->numJoints();
  if (velocity_limits.rows() != num_joints || acceleration_limits.rows() != num_joints)
  {
    TESSERACT_LOG_ERROR("ToppraParameterization: velocity and acceleration limits must have one row per joint");
    return false;
  }

  InstructionsTrajectory trajectory(flattened);

  // Keep the waypoints that move at least one joint, and remember which of them each waypoint maps to
  std::vector<Eigen::VectorXd> points;
  std::vector<std::size_t> mapping;
  for (Eigen::Index p = 0; p < trajectory.size(); ++p)
  {
    const Eigen::VectorXd& position = trajectory.getPosition(p);
    if (points.empty() || (position - points.back()).cwiseAbs().maxCoeff() > ci_profile->min_angle_change)
      points.push_back(position);

    mapping.push_back(points.size() - 1);
  }

  if (points.size() == 1)
  {
    TESSERACT_LOG_DEBUG("Trajectory is parameterized with 0.0 dynamics since it only contains a single distinct "
                        "waypoint.");
    for (Eigen::Index i = 0; i < trajectory.size(); ++i)
      trajectory.setData(i, Eigen::VectorXd::Zero(num_joints), Eigen::VectorXd::Zero(num_joints), 0);
    return true;
  }

  // The path: a spline through the waypoints over their cumulative joint-space chord length
  Eigen::VectorXd abscissae(static_cast<Eigen::Index>(points.size()));
  abscissae[0] = 0;
  for (std::size_t i = 1; i < points.size(); ++i)
    abscissae[static_cast<Eigen::Index>(i)] =
        abscissae[static_cast<Eigen::Index>(i) - 1] + (points[i] - points[i - 1]).norm();

  auto path = std::make_shared<SplinePath>(points, abscissae);

  const double deviation = path->maxDeviationFromPolyline(points);
  if (deviation > ci_profile->max_path_deviation)
  {
    TESSERACT_LOG_ERROR("ToppraParameterization: the spline through the waypoints strays {} rad from the straight "
                        "segments between them, more than the allowed {} rad. The waypoints are too sparse to "
                        "parameterize as given.",
                        deviation,
                        ci_profile->max_path_deviation);
    return false;
  }

  // The limits
  toppra::LinearConstraintPtrs constraints;
  constraints.push_back(std::make_shared<toppra::constraint::LinearJointVelocity>(
      velocity_limits.col(0) * ci_profile->max_velocity_scaling_factor,
      velocity_limits.col(1) * ci_profile->max_velocity_scaling_factor));

  auto acceleration_constraint = std::make_shared<toppra::constraint::LinearJointAcceleration>(
      acceleration_limits.col(0) * ci_profile->max_acceleration_scaling_factor,
      acceleration_limits.col(1) * ci_profile->max_acceleration_scaling_factor);
  acceleration_constraint->discretizationType(toppra::Interpolation);
  constraints.push_back(acceleration_constraint);

  if (ci_profile->max_translational_velocity > 0.0 || ci_profile->max_rotational_velocity > 0.0)
  {
    const Eigen::Isometry3d tcp_offset = env.findTCPOffset(manip_info);
    if (ci_profile->max_translational_velocity > 0.0)
      constraints.push_back(std::make_shared<TcpVelocityNorm>(jg,
                                                              manip_info.tcp_frame,
                                                              tcp_offset.translation(),
                                                              twistSelection(true),
                                                              ci_profile->max_translational_velocity));

    if (ci_profile->max_rotational_velocity > 0.0)
      constraints.push_back(std::make_shared<TcpVelocityNorm>(jg,
                                                              manip_info.tcp_frame,
                                                              tcp_offset.translation(),
                                                              twistSelection(false),
                                                              ci_profile->max_rotational_velocity));
  }

  // Solve for the squared path velocity at the grid points, starting and ending at rest
  std::vector<Eigen::Index> waypoint_index;
  const toppra::Vector grid = createGrid(abscissae, ci_profile->max_grid_step, waypoint_index);

  toppra::algorithm::TOPPRA algorithm(constraints, path);
  algorithm.setGridpoints(grid);
  const toppra::ReturnCode return_code = algorithm.computePathParametrization(0, 0);
  if (return_code != toppra::ReturnCode::OK)
  {
    TESSERACT_LOG_ERROR("ToppraParameterization: unable to parameterize trajectory, toppra return code {}.",
                        static_cast<int>(return_code));
    return false;
  }

  const toppra::Vector& squared_velocity = algorithm.getParameterizationData().parametrization;
  const Eigen::Index num_grid = grid.size();

  // Between grid points the path acceleration is constant, which gives the time of each interval in closed form
  Eigen::VectorXd path_velocity = squared_velocity.cwiseMax(0.0).cwiseSqrt();
  Eigen::VectorXd time(num_grid);
  time[0] = 0;
  for (Eigen::Index k = 0; k + 1 < num_grid; ++k)
  {
    const double velocity_sum = path_velocity[k] + path_velocity[k + 1];
    if (!(velocity_sum > 0.0))
    {
      TESSERACT_LOG_ERROR("ToppraParameterization: the path velocity is zero over a whole grid interval.");
      return false;
    }
    time[k + 1] = time[k] + (2.0 * (grid[k + 1] - grid[k]) / velocity_sum);
  }

  auto interval_acceleration = [&](Eigen::Index k) {
    return (squared_velocity[k + 1] - squared_velocity[k]) / (2.0 * (grid[k + 1] - grid[k]));
  };

  // Write the dynamics of each distinct waypoint, then hand them to every waypoint that maps to it
  std::vector<Eigen::VectorXd> velocities(points.size());
  std::vector<Eigen::VectorXd> accelerations(points.size());
  std::vector<double> times(points.size());
  for (std::size_t i = 0; i < points.size(); ++i)
  {
    const Eigen::Index k = waypoint_index[i];
    double path_acceleration{ 0 };
    if (k == 0)
      path_acceleration = interval_acceleration(0);
    else if (k == num_grid - 1)
      path_acceleration = interval_acceleration(num_grid - 2);
    else
      path_acceleration = 0.5 * (interval_acceleration(k - 1) + interval_acceleration(k));

    const Eigen::VectorXd tangent = path->eval_single(grid[k], 1);
    const Eigen::VectorXd curvature = path->eval_single(grid[k], 2);
    velocities[i] = tangent * path_velocity[k];
    accelerations[i] = (curvature * squared_velocity[k]) + (tangent * path_acceleration);
    times[i] = time[k];
  }

  for (Eigen::Index i = 0; i < trajectory.size(); ++i)
  {
    const std::size_t point = mapping[static_cast<std::size_t>(i)];
    trajectory.setData(i, velocities[point], accelerations[point], times[point]);
  }

  return true;
}

}  // namespace tesseract::time_parameterization
