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
#include <toppra/constraint.hpp>
#include <toppra/constraint/cartesian_velocity_norm.hpp>
#include <toppra/constraint/linear_joint_acceleration.hpp>
#include <toppra/constraint/linear_joint_velocity.hpp>
#include <toppra/geometric_path.hpp>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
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
#include <tesseract/command_language/poly/move_instruction_poly.h>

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

/** @brief The tool center point whose motion is limited, and which part of its twist: translation or rotation */
struct TcpTwist
{
  std::shared_ptr<const tesseract::kinematics::JointGroup> joint_group;
  tesseract::common::LinkId tcp_frame;
  Eigen::Vector3d tcp_point;
  bool translational{ true };

  /** @brief The derivative of the selected part of the tool pose along the path: the Jacobian times the tangent */
  Eigen::Vector3d firstDerivative(const toppra::GeometricPath& path, double s) const
  {
    const Eigen::MatrixXd jacobian = joint_group->calcJacobian(path.eval_single(s, 0), tcp_frame, tcp_point);
    const Eigen::VectorXd twist = jacobian * path.eval_single(s, 1);
    return translational ? twist.head<3>() : twist.tail<3>();
  }

  /** @brief The second derivative along the path, by a central difference of the first */
  Eigen::Vector3d secondDerivative(const toppra::GeometricPath& path, double s) const
  {
    constexpr double STEP = 1e-5;
    const toppra::Bound interval = path.pathInterval();
    const double lower = std::max(s - STEP, interval[0]);
    const double upper = std::min(s + STEP, interval[1]);
    return (firstDerivative(path, upper) - firstDerivative(path, lower)) / (upper - lower);
  }
};

/** @brief A limit that depends on the position along the path. Infinite where there is none. */
using LimitAlongPath = std::function<double(double)>;

/** @brief Limits the translational or the rotational speed of the tool center point */
class TcpVelocityNorm : public toppra::constraint::CartesianVelocityNorm
{
public:
  TcpVelocityNorm(TcpTwist twist, LimitAlongPath limit) : twist_(std::move(twist)), limit_(std::move(limit))
  {
    // The velocity is divided by its limit, so the limit on the scaled velocity is one everywhere
    m_S = toppra::Matrix::Zero(6, 6);
    const Eigen::Index offset = twist_.translational ? 0 : 3;
    m_S.block<3, 3>(offset, offset).setIdentity();
    m_limit = 1.0;
  }

protected:
  void computeVelocityLimit(toppra::value_type s) override { scale_ = 1.0 / limit_(s); }

  void computeVelocity(const toppra::Vector& q, const toppra::Vector& qdot, toppra::Vector& v) override
  {
    v = scale_ * (twist_.joint_group->calcJacobian(q, twist_.tcp_frame, twist_.tcp_point) * qdot);
  }

private:
  TcpTwist twist_;
  LimitAlongPath limit_;
  double scale_{ 0 };
};

/**
 * @brief Limits the norm of the translational or the rotational acceleration of the tool center point
 * @details With p(s) the tool position along the path, x the squared path velocity and u the path acceleration, the
 * tool acceleration is p'' x + p' u. Its squared norm is a quadratic form in (x, u), so the limit is an ellipse in
 * the (x, u) plane, whatever the direction of the acceleration in space. With the Cholesky factor L of that form,
 * z = L^T (x, u) maps the ellipse onto a disc, which is approximated from the inside by a regular polygon. The limit
 * is therefore never exceeded.
 *
 * The polygon has its corners on the axes of z. These are the directions of a purely centripetal and of a purely
 * tangential acceleration, so a sustained corner and a straight stretch get the full limit, and only mixed
 * accelerations lose, at most 1 - cos(pi / sides) of it. Because the corners of a polygon are also corners of the one
 * with twice the sides, the feasible set, and with it the speed, can only grow when the number of sides is doubled.
 */
class TcpAccelerationNorm : public toppra::LinearConstraint
{
public:
  TcpAccelerationNorm(TcpTwist twist, LimitAlongPath limit, int sides)
    : toppra::LinearConstraint(sides, 2, true, false, false), twist_(std::move(twist)), limit_(std::move(limit))
  {
  }

protected:
  void computeParams_impl(const toppra::GeometricPath& path,
                          const toppra::Vector& gridpoints,
                          toppra::Vectors& a,
                          toppra::Vectors& b,
                          toppra::Vectors& c,
                          toppra::Matrices& F,
                          toppra::Vectors& g,
                          toppra::Bounds& /*ubound*/,
                          toppra::Bounds& /*xbound*/) override
  {
    // The polygon, for an acceleration divided by its limit: the same at every grid point
    const Eigen::Index sides = nbConstraints();
    const double half_angle = EIGEN_PI / static_cast<double>(sides);
    for (Eigen::Index k = 0; k < sides; ++k)
    {
      const double angle = static_cast<double>((2 * k) + 1) * half_angle;
      F[0](k, 0) = std::cos(angle);
      F[0](k, 1) = std::sin(angle);
    }
    g[0].setConstant(std::cos(half_angle));

    for (Eigen::Index i = 0; i < gridpoints.size(); ++i)
    {
      const double s = gridpoints[i];
      const Eigen::Vector3d first = twist_.firstDerivative(path, s);
      const Eigen::Vector3d second = twist_.secondDerivative(path, s);

      Eigen::Matrix2d form;
      form << second.dot(second), second.dot(first), second.dot(first), first.dot(first);
      // Keeps the factorization defined where the form is singular, as on a straight stretch
      form.diagonal().array() += 1e-12 * (1.0 + form.trace());
      const Eigen::Matrix2d factor = form.llt().matrixL();

      const double scale = 1.0 / limit_(s);
      a[static_cast<std::size_t>(i)] << scale * factor(1, 0), scale * factor(1, 1);
      b[static_cast<std::size_t>(i)] << scale * factor(0, 0), 0.0;
      c[static_cast<std::size_t>(i)].setZero();
    }
  }

private:
  TcpTwist twist_;
  LimitAlongPath limit_;
};

/** @brief The limits on the motion of the tool center point. Infinite where there is none. */
struct TcpLimits
{
  double translational_velocity{ std::numeric_limits<double>::infinity() };
  double rotational_velocity{ std::numeric_limits<double>::infinity() };
  double translational_acceleration{ std::numeric_limits<double>::infinity() };
  double rotational_acceleration{ std::numeric_limits<double>::infinity() };

  /** @brief A limit applies only when it is positive */
  static double resolve(double value, double fallback) { return value > 0.0 ? value : fallback; }
};

/**
 * @brief The value of one tool limit along the path
 * @details The stretch between two waypoints takes the limit of the move that ends at the second one. A waypoint
 * itself, where two moves meet, takes the smaller of the two.
 */
LimitAlongPath limitAlongPath(const Eigen::VectorXd& abscissae,
                              const std::vector<TcpLimits>& segment_limits,
                              double TcpLimits::*member)
{
  std::vector<double> values;
  values.reserve(segment_limits.size());
  for (const TcpLimits& limits : segment_limits)
    values.push_back(limits.*member);

  return [abscissae, values](double s) {
    const double* begin = abscissae.data();
    const double* end = begin + abscissae.size();
    auto upper = static_cast<Eigen::Index>(std::upper_bound(begin, end, s) - begin);
    const Eigen::Index segment = std::clamp<Eigen::Index>(upper - 1, 0, abscissae.size() - 2);
    double value = values[static_cast<std::size_t>(segment)];
    if (segment > 0 && s <= abscissae[segment])
      value = std::min(value, values[static_cast<std::size_t>(segment) - 1]);
    return value;
  };
}

/** @brief True if the limit applies anywhere along the path */
bool isLimited(const std::vector<TcpLimits>& segment_limits, double TcpLimits::*member)
{
  return std::any_of(segment_limits.begin(), segment_limits.end(), [member](const TcpLimits& limits) {
    return std::isfinite(limits.*member);
  });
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

  if (ci_profile->cartesian_acceleration_polygon_sides < 4 || ci_profile->cartesian_acceleration_polygon_sides % 4 != 0)
    throw std::runtime_error("ToppraParameterization, cartesian acceleration polygon sides must be a multiple of "
                             "four!");

  const Eigen::Index num_joints = jg->numJoints();
  if (velocity_limits.rows() != num_joints || acceleration_limits.rows() != num_joints)
  {
    TESSERACT_LOG_ERROR("ToppraParameterization: velocity and acceleration limits must have one row per joint");
    return false;
  }

  InstructionsTrajectory trajectory(flattened);

  // The tool limits of the composite, and of each move where its profile overrides them
  TcpLimits composite_limits;
  composite_limits.translational_velocity =
      TcpLimits::resolve(ci_profile->max_translational_velocity, composite_limits.translational_velocity);
  composite_limits.rotational_velocity =
      TcpLimits::resolve(ci_profile->max_rotational_velocity, composite_limits.rotational_velocity);
  composite_limits.translational_acceleration =
      TcpLimits::resolve(ci_profile->max_translational_acceleration, composite_limits.translational_acceleration);
  composite_limits.rotational_acceleration =
      TcpLimits::resolve(ci_profile->max_rotational_acceleration, composite_limits.rotational_acceleration);

  auto move_limits = [&](Eigen::Index index) {
    const auto& mi =
        flattened[static_cast<std::size_t>(index)].get().as<tesseract::command_language::MoveInstructionPoly>();
    auto move_profile = profiles.getProfile<ToppraMoveProfile>(name_, mi.getProfile(name_));
    if (!move_profile)
      return composite_limits;

    TcpLimits limits;
    limits.translational_velocity =
        TcpLimits::resolve(move_profile->max_translational_velocity, composite_limits.translational_velocity);
    limits.rotational_velocity =
        TcpLimits::resolve(move_profile->max_rotational_velocity, composite_limits.rotational_velocity);
    limits.translational_acceleration =
        TcpLimits::resolve(move_profile->max_translational_acceleration, composite_limits.translational_acceleration);
    limits.rotational_acceleration =
        TcpLimits::resolve(move_profile->max_rotational_acceleration, composite_limits.rotational_acceleration);
    return limits;
  };

  // Keep the waypoints that move at least one joint, and remember which of them each waypoint maps to. The stretch
  // that leads to a kept waypoint takes the tool limits of the move that first arrives there.
  std::vector<Eigen::VectorXd> points;
  std::vector<std::size_t> mapping;
  std::vector<TcpLimits> segment_limits;
  for (Eigen::Index p = 0; p < trajectory.size(); ++p)
  {
    const Eigen::VectorXd& position = trajectory.getPosition(p);
    if (points.empty())
    {
      points.push_back(position);
    }
    else if ((position - points.back()).cwiseAbs().maxCoeff() > ci_profile->min_angle_change)
    {
      points.push_back(position);
      segment_limits.push_back(move_limits(p));
    }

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

  const bool tool_limited = isLimited(segment_limits, &TcpLimits::translational_velocity) ||
                            isLimited(segment_limits, &TcpLimits::rotational_velocity) ||
                            isLimited(segment_limits, &TcpLimits::translational_acceleration) ||
                            isLimited(segment_limits, &TcpLimits::rotational_acceleration);
  const Eigen::Vector3d tcp_point =
      tool_limited ? Eigen::Vector3d(env.findTCPOffset(manip_info).translation()) : Eigen::Vector3d::Zero();
  for (const bool translational : { true, false })
  {
    const TcpTwist twist{ jg, manip_info.tcp_frame, tcp_point, translational };

    double TcpLimits::*velocity = translational ? &TcpLimits::translational_velocity : &TcpLimits::rotational_velocity;
    if (isLimited(segment_limits, velocity))
      constraints.push_back(
          std::make_shared<TcpVelocityNorm>(twist, limitAlongPath(abscissae, segment_limits, velocity)));

    double TcpLimits::*acceleration =
        translational ? &TcpLimits::translational_acceleration : &TcpLimits::rotational_acceleration;
    if (isLimited(segment_limits, acceleration))
      constraints.push_back(
          std::make_shared<TcpAccelerationNorm>(twist,
                                                limitAlongPath(abscissae, segment_limits, acceleration),
                                                ci_profile->cartesian_acceleration_polygon_sides));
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
