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
#include <boost/math/tools/minima.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/toppra/toppra_parameterization.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization_profiles.h>
#include <tesseract/time_parameterization/toppra/rigid_body_dynamics.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>

#include <tesseract/common/interpolators.h>
#include <tesseract/common/kinematic_limits.h>
#include <tesseract/common/logging.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/environment/environment.h>
#include <tesseract/scene_graph/graph.h>
#include <tesseract/scene_graph/joint.h>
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

/** @brief The kinds of limit on the motion */
enum Limit : std::size_t
{
  JOINT_VELOCITY,
  JOINT_ACCELERATION,
  TCP_TRANSLATIONAL_VELOCITY,
  TCP_ROTATIONAL_VELOCITY,
  TCP_TRANSLATIONAL_ACCELERATION,
  TCP_ROTATIONAL_ACCELERATION,
  JOINT_TORQUE,
  NUM_LIMITS
};

const std::array<const char*, NUM_LIMITS> LIMIT_NAMES = { "joint velocity",
                                                          "joint acceleration",
                                                          "translational velocity of the tool center point",
                                                          "rotational velocity of the tool center point",
                                                          "translational acceleration of the tool center point",
                                                          "rotational acceleration of the tool center point",
                                                          "joint torque" };

/** @brief A limit that depends on the position along the path. Infinite where there is none. */
using LimitAlongPath = std::function<double(double)>;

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

/** @brief The limits of the motion as given, before any tightening */
struct Limits
{
  Eigen::VectorXd velocity_lower;
  Eigen::VectorXd velocity_upper;
  Eigen::VectorXd acceleration_lower;
  Eigen::VectorXd acceleration_upper;

  /** @brief The limits on the tool center point, empty where there is none anywhere along the path */
  std::array<LimitAlongPath, NUM_LIMITS> tool;

  /** @brief The joint torque limits, empty when the torque is not limited */
  Eigen::VectorXd torque_lower;
  Eigen::VectorXd torque_upper;

  /** @brief The viscous friction of each joint, and the viscous torque at the velocity limit */
  Eigen::VectorXd viscous_friction;
  Eigen::VectorXd viscous_torque_at_velocity_limit;

  bool hasToolLimit() const
  {
    return std::any_of(tool.begin(), tool.end(), [](const LimitAlongPath& limit) { return static_cast<bool>(limit); });
  }
};

/** @brief The tool center point */
struct Tcp
{
  std::shared_ptr<const tesseract::kinematics::JointGroup> joint_group;
  tesseract::common::LinkId frame;
  Eigen::Vector3d point;
};

/** @brief The rigid-body dynamics of the group and the Coulomb friction of its joints */
struct Dynamics
{
  std::unique_ptr<RigidBodyDynamics> model;
  Eigen::VectorXd coulomb_friction;
};

/** @brief What the limits need to know of the path at one position */
struct PathSample
{
  double position{ 0 };
  /** @brief The first and second derivative of the joint values along the path */
  Eigen::VectorXd tangent;
  Eigen::VectorXd curvature;
  /** @brief The derivative of the tool pose along the path, as a twist, and the derivative of that twist */
  Eigen::Matrix<double, 6, 1> twist{ Eigen::Matrix<double, 6, 1>::Zero() };
  Eigen::Matrix<double, 6, 1> twist_derivative{ Eigen::Matrix<double, 6, 1>::Zero() };
  /**
   * @brief The joint torque along the path is torque_acceleration u + torque_velocity x + torque_static, without
   * viscous friction: the inertial torque of the path acceleration, that of the squared path velocity (centripetal and
   * Coriolis terms included), and gravity with Coulomb friction. Empty when the torque is not limited.
   */
  Eigen::VectorXd torque_acceleration;
  Eigen::VectorXd torque_velocity;
  Eigen::VectorXd torque_static;
};

/**
 * @brief Evaluates the path at one position
 * @param tcp The tool center point, or null when no limit concerns it and its Jacobian is not needed
 * @param dynamics The dynamics of the group, or null when the torque is not limited
 */
PathSample samplePath(const toppra::GeometricPath& path, const Tcp* tcp, const Dynamics* dynamics, double s)
{
  PathSample sample;
  sample.position = s;
  sample.tangent = path.eval_single(s, 1);
  sample.curvature = path.eval_single(s, 2);

  if (dynamics != nullptr)
  {
    // The inverse dynamics is M q'' + C(q, q') q' + g: with a zero velocity and the tangent as acceleration it gives
    // M q', with the tangent as velocity and the curvature as acceleration M q'' + C(q, q') q'
    const Eigen::VectorXd q = path.eval_single(s, 0);
    const Eigen::VectorXd gravity = dynamics->model->gravity(q);
    sample.torque_acceleration =
        dynamics->model->inverseDynamics(q, Eigen::VectorXd::Zero(q.size()), sample.tangent) - gravity;
    sample.torque_velocity = dynamics->model->inverseDynamics(q, sample.tangent, sample.curvature) - gravity;
    sample.torque_static = gravity + dynamics->coulomb_friction.cwiseProduct(sample.tangent.cwiseSign());
  }

  if (tcp == nullptr)
    return sample;

  auto twist = [&](double position) -> Eigen::Matrix<double, 6, 1> {
    return tcp->joint_group->calcJacobian(path.eval_single(position, 0), tcp->frame, tcp->point) *
           path.eval_single(position, 1);
  };
  sample.twist = twist(s);

  // The derivative of the twist by a central difference along the path, one-sided at its ends
  constexpr double STEP = 1e-5;
  const toppra::Bound interval = path.pathInterval();
  const double lower = std::max(s - STEP, interval[0]);
  const double upper = std::min(s + STEP, interval[1]);
  sample.twist_derivative = (twist(upper) - twist(lower)) / (upper - lower);
  return sample;
}

/** @brief How far a value is from zero relative to the bound on its side: one at the bound */
double boundRatio(double value, double lower, double upper)
{
  if (value > 0.0)
    return upper > 0.0 ? value / upper : std::numeric_limits<double>::infinity();
  if (value < 0.0)
    return lower < 0.0 ? value / lower : std::numeric_limits<double>::infinity();
  return 0.0;
}

/**
 * @brief How far each limit is used at one position of the motion: one at the limit
 * @param x The squared path velocity there
 * @param u The path acceleration there
 */
std::array<double, NUM_LIMITS> limitRatios(const Limits& limits, const PathSample& sample, double x, double u)
{
  std::array<double, NUM_LIMITS> ratios{};
  x = std::max(x, 0.0);
  const double path_velocity = std::sqrt(x);

  for (Eigen::Index j = 0; j < sample.tangent.size(); ++j)
  {
    ratios[JOINT_VELOCITY] =
        std::max(ratios[JOINT_VELOCITY],
                 boundRatio(sample.tangent[j] * path_velocity, limits.velocity_lower[j], limits.velocity_upper[j]));
    ratios[JOINT_ACCELERATION] = std::max(ratios[JOINT_ACCELERATION],
                                          boundRatio((sample.curvature[j] * x) + (sample.tangent[j] * u),
                                                     limits.acceleration_lower[j],
                                                     limits.acceleration_upper[j]));
    if (limits.torque_lower.size() > 0)
    {
      const double torque = (sample.torque_acceleration[j] * u) + (sample.torque_velocity[j] * x) +
                            sample.torque_static[j] + (limits.viscous_friction[j] * sample.tangent[j] * path_velocity);
      ratios[JOINT_TORQUE] =
          std::max(ratios[JOINT_TORQUE], boundRatio(torque, limits.torque_lower[j], limits.torque_upper[j]));
    }
  }

  for (const bool translational : { true, false })
  {
    const Eigen::Vector3d first = translational ? sample.twist.head<3>() : sample.twist.tail<3>();
    const Eigen::Vector3d second =
        translational ? sample.twist_derivative.head<3>() : sample.twist_derivative.tail<3>();

    const Limit velocity = translational ? TCP_TRANSLATIONAL_VELOCITY : TCP_ROTATIONAL_VELOCITY;
    if (limits.tool[velocity])
      ratios[velocity] = first.norm() * path_velocity / limits.tool[velocity](sample.position);

    const Limit acceleration = translational ? TCP_TRANSLATIONAL_ACCELERATION : TCP_ROTATIONAL_ACCELERATION;
    if (limits.tool[acceleration])
      ratios[acceleration] = ((second * x) + (first * u)).norm() / limits.tool[acceleration](sample.position);
  }
  return ratios;
}

/**
 * @brief What the constraints share: the path at the grid points, the limits, and the factors, at most one, by which
 * each limit is tightened at each grid point
 */
struct Problem
{
  Limits limits;
  std::vector<PathSample> grid;
  std::array<Eigen::VectorXd, NUM_LIMITS> tightening;

  /** @brief The index of the grid point at a position */
  std::size_t gridIndex(double s) const
  {
    auto after = std::lower_bound(grid.begin(), grid.end(), s, [](const PathSample& sample, double position) {
      return sample.position < position - 1e-12;
    });
    return std::min(static_cast<std::size_t>(after - grid.begin()), grid.size() - 1);
  }

  /** @brief The tightened tool limit at a grid point, infinite where there is none */
  double toolLimit(Limit limit, std::size_t index) const
  {
    return limits.tool[limit](grid[index].position) * tightening[limit][static_cast<Eigen::Index>(index)];
  }
};

/** @brief The joint velocity limits, tightened per grid point */
class JointVelocityBounds : public toppra::constraint::LinearJointVelocity
{
public:
  // Constructed with the limits as given: the constructor of the base class for varying limits compares its limits
  // before they are set
  JointVelocityBounds(std::shared_ptr<const Problem> problem)
    : toppra::constraint::LinearJointVelocity(problem->limits.velocity_lower, problem->limits.velocity_upper)
    , problem_(std::move(problem))
  {
  }

protected:
  void computeVelocityLimits(toppra::value_type s) override
  {
    const double factor = problem_->tightening[JOINT_VELOCITY][static_cast<Eigen::Index>(problem_->gridIndex(s))];
    m_lower = problem_->limits.velocity_lower * factor;
    m_upper = problem_->limits.velocity_upper * factor;
  }

private:
  std::shared_ptr<const Problem> problem_;
};

/** @brief The joint acceleration limits, tightened per grid point */
class JointAccelerationBounds : public toppra::LinearConstraint
{
public:
  JointAccelerationBounds(std::shared_ptr<const Problem> problem)
    : toppra::LinearConstraint(2 * problem->limits.acceleration_lower.size(),
                               problem->limits.acceleration_lower.size(),
                               true,
                               false,
                               false)
    , problem_(std::move(problem))
  {
  }

protected:
  void computeParams_impl(const toppra::GeometricPath& /*path*/,
                          const toppra::Vector& gridpoints,
                          toppra::Vectors& a,
                          toppra::Vectors& b,
                          toppra::Vectors& c,
                          toppra::Matrices& F,
                          toppra::Vectors& g,
                          toppra::Bounds& /*ubound*/,
                          toppra::Bounds& /*xbound*/) override
  {
    // lower <= q'' x + q' u <= upper. The acceleration is divided by the tightening factor, so the bounds stay put.
    const Eigen::Index dof = nbVariables();
    F[0].topRows(dof).setIdentity();
    F[0].bottomRows(dof).setZero();
    F[0].bottomRows(dof).diagonal().setConstant(-1);
    g[0].head(dof) = problem_->limits.acceleration_upper;
    g[0].tail(dof) = -problem_->limits.acceleration_lower;

    for (std::size_t i = 0; i < static_cast<std::size_t>(gridpoints.size()); ++i)
    {
      const double scale = 1.0 / problem_->tightening[JOINT_ACCELERATION][static_cast<Eigen::Index>(i)];
      a[i] = problem_->grid[i].tangent * scale;
      b[i] = problem_->grid[i].curvature * scale;
      c[i].setZero();
    }
  }

private:
  std::shared_ptr<const Problem> problem_;
};

/**
 * @brief The joint torque limits, tightened per grid point
 * @details The torque is affine in the squared path velocity and the path acceleration. The inertial part is divided
 * by the tightening factor, so gravity and Coulomb friction keep their full value. Viscous friction grows with the
 * square root of the squared path velocity, which no linear constraint can express: room is kept for the viscous
 * torque at the velocity limit, and the verification checks the actual one.
 */
class JointTorqueBounds : public toppra::LinearConstraint
{
public:
  JointTorqueBounds(std::shared_ptr<const Problem> problem)
    : toppra::LinearConstraint(2 * problem->limits.torque_lower.size(),
                               problem->limits.torque_lower.size(),
                               true,
                               false,
                               false)
    , problem_(std::move(problem))
  {
  }

protected:
  void computeParams_impl(const toppra::GeometricPath& /*path*/,
                          const toppra::Vector& gridpoints,
                          toppra::Vectors& a,
                          toppra::Vectors& b,
                          toppra::Vectors& c,
                          toppra::Matrices& F,
                          toppra::Vectors& g,
                          toppra::Bounds& /*ubound*/,
                          toppra::Bounds& /*xbound*/) override
  {
    const Limits& limits = problem_->limits;
    const Eigen::Index dof = nbVariables();
    F[0].topRows(dof).setIdentity();
    F[0].bottomRows(dof).setZero();
    F[0].bottomRows(dof).diagonal().setConstant(-1);
    g[0].head(dof) = limits.torque_upper - limits.viscous_torque_at_velocity_limit;
    g[0].tail(dof) = -(limits.torque_lower + limits.viscous_torque_at_velocity_limit);

    for (std::size_t i = 0; i < static_cast<std::size_t>(gridpoints.size()); ++i)
    {
      const double scale = 1.0 / problem_->tightening[JOINT_TORQUE][static_cast<Eigen::Index>(i)];
      a[i] = problem_->grid[i].torque_acceleration * scale;
      b[i] = problem_->grid[i].torque_velocity * scale;
      c[i] = problem_->grid[i].torque_static;
    }
  }

private:
  std::shared_ptr<const Problem> problem_;
};

/** @brief Limits the translational or the rotational speed of the tool center point */
class TcpVelocityNorm : public toppra::constraint::CartesianVelocityNorm
{
public:
  TcpVelocityNorm(std::shared_ptr<const Problem> problem, bool translational)
    : problem_(std::move(problem)), limit_(translational ? TCP_TRANSLATIONAL_VELOCITY : TCP_ROTATIONAL_VELOCITY)
  {
    // The velocity is divided by its limit, so the limit on the scaled velocity is one everywhere
    m_S = toppra::Matrix::Zero(6, 6);
    const Eigen::Index offset = translational ? 0 : 3;
    m_S.block<3, 3>(offset, offset).setIdentity();
    m_limit = 1.0;
  }

protected:
  void computeVelocityLimit(toppra::value_type s) override { index_ = problem_->gridIndex(s); }

  void computeVelocity(const toppra::Vector& /*q*/, const toppra::Vector& /*qdot*/, toppra::Vector& v) override
  {
    v = problem_->grid[index_].twist / problem_->toolLimit(limit_, index_);
  }

private:
  std::shared_ptr<const Problem> problem_;
  Limit limit_;
  std::size_t index_{ 0 };
};

/**
 * @brief Limits the norm of the translational or the rotational acceleration of the tool center point
 * @details With p(s) the tool position along the path, x the squared path velocity and u the path acceleration, the
 * tool acceleration is p'' x + p' u. It lies in the plane spanned by p' and p'', whatever its direction in space.
 * With e1 the direction of p' and e2 the direction of the part of p'' across it, p'' = along e1 + across e2, and the
 * acceleration has the coordinates
 *
 *   z = (across x, along x + |p'| u)
 *
 * in that orthonormal basis: the first is centripetal, the second tangential. Its norm is the norm of z, so the
 * limit is a disc in z, which is approximated from the inside by a regular polygon.
 *
 * The polygon has its corners on the axes of z, so a sustained corner and a straight stretch get the full limit,
 * and only mixed accelerations lose, at most 1 - cos(pi / sides) of it. Because the corners of a polygon are also
 * corners of the one with twice the sides, the feasible set, and with it the speed, can only grow when the number
 * of sides is doubled.
 *
 * The coordinates are taken from the vectors directly. Factorizing the quadratic form of the norm instead would
 * divide by the size of p'' where the path is straight and that size is round-off.
 */
class TcpAccelerationNorm : public toppra::LinearConstraint
{
public:
  TcpAccelerationNorm(std::shared_ptr<const Problem> problem, bool translational, int sides)
    : toppra::LinearConstraint(sides, 2, true, false, false)
    , problem_(std::move(problem))
    , translational_(translational)
    , limit_(translational ? TCP_TRANSLATIONAL_ACCELERATION : TCP_ROTATIONAL_ACCELERATION)
  {
  }

protected:
  void computeParams_impl(const toppra::GeometricPath& /*path*/,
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
    const double half_angle = M_PI / static_cast<double>(sides);
    for (Eigen::Index k = 0; k < sides; ++k)
    {
      const double angle = static_cast<double>((2 * k) + 1) * half_angle;
      F[0](k, 0) = std::cos(angle);
      F[0](k, 1) = std::sin(angle);
    }
    g[0].setConstant(std::cos(half_angle));

    for (std::size_t i = 0; i < static_cast<std::size_t>(gridpoints.size()); ++i)
    {
      const PathSample& sample = problem_->grid[i];
      const Eigen::Vector3d first = translational_ ? sample.twist.head<3>() : sample.twist.tail<3>();
      const Eigen::Vector3d second =
          translational_ ? sample.twist_derivative.head<3>() : sample.twist_derivative.tail<3>();

      // The second derivative, split into its part along the first and its part across it
      const double first_norm = first.norm();
      double along = 0;
      Eigen::Vector3d across = second;
      if (first_norm > 0.0)
      {
        const Eigen::Vector3d direction = first / first_norm;
        along = second.dot(direction);
        across -= along * direction;
      }

      const double scale = 1.0 / problem_->toolLimit(limit_, i);
      a[i] << 0.0, scale * first_norm;
      b[i] << scale * across.norm(), scale * along;
      c[i].setZero();
    }
  }

private:
  std::shared_ptr<const Problem> problem_;
  bool translational_;
  Limit limit_;
};

/** @brief The largest use of any limit found along the motion: one at the limit */
struct Verification
{
  double ratio{ 0 };
  Limit limit{ JOINT_VELOCITY };
};

/**
 * @brief Use of a limit within this fraction of one, at a sample between grid points, is refined to its maximum
 * @details Evenly spaced samples can miss a sharp peak between them: on tight turns three samples per interval
 * underestimated the joint acceleration by up to 0.7 %. The band leaves room for several times that.
 */
constexpr double REFINE_BAND = 0.05;

/**
 * @brief Checks every limit along the motion and tightens the limits around the places where one is exceeded
 * @details The solver keeps the limits at the grid points. Between them the squared path velocity is linear and the
 * path acceleration constant, while the path itself curves on, so a limit can be exceeded there by a small amount.
 * Each interval is checked at both ends and at evenly spaced samples in between, against the limits as given. Where
 * the largest sampled use of a limit comes within REFINE_BAND of one, its maximum between the neighbouring samples
 * is located with Brent's method, so a peak between samples is not missed. Where a limit is used beyond one plus
 * the tolerance, the limit at the two grid points of the interval is tightened by 1.05 times the excess for the next
 * round.
 * @return The largest use found, before the tightening
 */
Verification verifyAndTighten(Problem& problem,
                              const toppra::GeometricPath& path,
                              const Tcp* tcp,
                              const Dynamics* dynamics,
                              const toppra::Vector& squared_velocity,
                              int samples_per_interval,
                              double tolerance)
{
  Verification worst;
  const auto num_grid = static_cast<Eigen::Index>(problem.grid.size());

  std::array<Eigen::VectorXd, NUM_LIMITS> round;
  for (Eigen::VectorXd& factors : round)
    factors = Eigen::VectorXd::Ones(num_grid);

  for (Eigen::Index k = 0; k + 1 < num_grid; ++k)
  {
    const PathSample& begin = problem.grid[static_cast<std::size_t>(k)];
    const PathSample& end = problem.grid[static_cast<std::size_t>(k) + 1];
    const double length = end.position - begin.position;
    const double u = (squared_velocity[k + 1] - squared_velocity[k]) / (2.0 * length);

    // The use of every limit at an offset into the interval, where x grows linearly and u is constant
    const auto ratios_at = [&](double offset) {
      if (offset <= 0.0)
        return limitRatios(problem.limits, begin, squared_velocity[k], u);
      if (offset >= length)
        return limitRatios(problem.limits, end, squared_velocity[k + 1], u);
      return limitRatios(problem.limits,
                         samplePath(path, tcp, dynamics, begin.position + offset),
                         squared_velocity[k] + (2.0 * u * offset),
                         u);
    };

    // Both ends and the evenly spaced samples in between; the largest use of each limit and the sample it is at
    const int last = samples_per_interval + 1;
    const double spacing = length / static_cast<double>(last);
    std::array<double, NUM_LIMITS> interval{};
    std::array<int, NUM_LIMITS> at{};
    for (int n = 0; n <= last; ++n)
    {
      const std::array<double, NUM_LIMITS> ratios = ratios_at(spacing * static_cast<double>(n));
      for (std::size_t limit = 0; limit < NUM_LIMITS; ++limit)
      {
        if (ratios[limit] > interval[limit])
        {
          interval[limit] = ratios[limit];
          at[limit] = n;
        }
      }
    }

    // Where a limit comes close, locate its maximum between the samples on either side of the largest one
    for (std::size_t limit = 0; limit < NUM_LIMITS; ++limit)
    {
      if (interval[limit] < 1.0 - REFINE_BAND)
        continue;
      const double lower = spacing * static_cast<double>(std::max(at[limit] - 1, 0));
      const double upper = spacing * static_cast<double>(std::min(at[limit] + 1, last));
      std::uintmax_t iterations = 32;
      const auto refined = boost::math::tools::brent_find_minima(
          [&](double offset) { return -ratios_at(offset)[limit]; }, lower, upper, 24, iterations);
      interval[limit] = std::max(interval[limit], -refined.second);
    }

    for (std::size_t limit = 0; limit < NUM_LIMITS; ++limit)
    {
      if (interval[limit] > worst.ratio)
      {
        worst.ratio = interval[limit];
        worst.limit = static_cast<Limit>(limit);
      }
      if (interval[limit] > 1.0 + tolerance)
      {
        const double factor = 1.0 / (1.0 + (1.05 * (interval[limit] - 1.0)));
        round[limit][k] = std::min(round[limit][k], factor);
        round[limit][k + 1] = std::min(round[limit][k + 1], factor);
      }
    }
  }

  for (std::size_t limit = 0; limit < NUM_LIMITS; ++limit)
    problem.tightening[limit].array() *= round[limit].array();

  return worst;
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
/** @brief Parameterizes the instruction. Returns true if velocity, acceleration and time were written. */
/**
 * @brief The dynamics of the group and its torque limits, or null after logging why they cannot be had
 * @param limits Receives the torque limits, scaled, and the viscous friction
 */
std::unique_ptr<Dynamics> createDynamics(const ToppraCompositeProfile& profile,
                                         const tesseract::environment::Environment& env,
                                         const tesseract::kinematics::JointGroup& jg,
                                         const tesseract::common::ManipulatorInfo& manip_info,
                                         Limits& limits)
{
  const Eigen::Index num_joints = jg.numJoints();
  const std::vector<tesseract::common::JointId>& joint_ids = jg.getJointIds();

  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (!((profile.max_torque_scaling_factor > 0.0) && (profile.max_torque_scaling_factor <= 1.0)))
  {
    TESSERACT_LOG_ERROR("ToppraParameterization: the torque scaling factor must be in (0, 1]");
    return nullptr;
  }

  const auto per_joint = [num_joints](const Eigen::VectorXd& values) {
    return values.size() == 0 || values.size() == num_joints;
  };
  if (!per_joint(profile.torque_limits) || !per_joint(profile.coulomb_friction) || !per_joint(profile.viscous_friction))
  {
    TESSERACT_LOG_ERROR("ToppraParameterization: torque limits and friction must be empty or have one value per "
                        "joint");
    return nullptr;
  }

  Eigen::VectorXd torque = profile.torque_limits;
  if (torque.size() == 0)
  {
    torque.resize(num_joints);
    const auto scene_graph = env.getSceneGraph();
    for (Eigen::Index j = 0; j < num_joints; ++j)
    {
      const auto joint = scene_graph->getJoint(joint_ids[static_cast<std::size_t>(j)]);
      torque[j] = (joint != nullptr && joint->limits != nullptr) ? joint->limits->effort : 0.0;
    }
  }
  for (Eigen::Index j = 0; j < num_joints; ++j)
  {
    if (!(torque[j] > 0.0))
    {
      TESSERACT_LOG_ERROR("ToppraParameterization: the joint '{}' has no torque limit. Set the effort limit in the "
                          "scene graph or the torque limits of the profile.",
                          joint_ids[static_cast<std::size_t>(j)].name());
      return nullptr;
    }
  }

  auto dynamics = std::make_unique<Dynamics>();
  try
  {
    std::vector<Payload> payloads;
    if (profile.payload_mass > 0.0)
      payloads.push_back(Payload{
          manip_info.tcp_frame, profile.payload_mass, profile.payload_center_of_mass, profile.payload_inertia });
    dynamics->model = std::make_unique<RigidBodyDynamics>(
        *env.getSceneGraph(), env.getState(), joint_ids, jg.getBaseLinkId(), payloads);
  }
  catch (const std::exception& e)
  {
    TESSERACT_LOG_ERROR("ToppraParameterization: {}", e.what());
    return nullptr;
  }

  dynamics->coulomb_friction =
      profile.coulomb_friction.size() > 0 ? profile.coulomb_friction : Eigen::VectorXd::Zero(num_joints);
  limits.viscous_friction =
      profile.viscous_friction.size() > 0 ? profile.viscous_friction : Eigen::VectorXd::Zero(num_joints);
  limits.viscous_torque_at_velocity_limit =
      limits.viscous_friction.cwiseProduct(limits.velocity_lower.cwiseAbs().cwiseMax(limits.velocity_upper.cwiseAbs()));
  limits.torque_upper = torque * profile.max_torque_scaling_factor;
  limits.torque_lower = -limits.torque_upper;
  return dynamics;
}

bool parameterize(tesseract::command_language::CompositeInstruction& composite_instruction,
                  const tesseract::environment::Environment& env,
                  const tesseract::common::ProfileDictionary& profiles,
                  const std::string& name_,
                  ToppraParameterizationReport& report)
{
  auto flattened = composite_instruction.flatten(tesseract::command_language::moveFilter);
  if (flattened.empty())
    return true;

  const tesseract::common::ManipulatorInfo manip_info = composite_instruction.getManipulatorInfo();
  auto jg = env.getJointGroup(manip_info.manipulator);
  const tesseract::common::KinematicLimits kinematic_limits = jg->getLimits();
  Eigen::MatrixX2d velocity_limits{ kinematic_limits.velocity_limits };
  Eigen::MatrixX2d acceleration_limits{ kinematic_limits.acceleration_limits };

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

  if (!(ci_profile->limit_tolerance >= 0.0))
    throw std::runtime_error("ToppraParameterization, limit tolerance must not be negative!");

  if (ci_profile->verification_samples < 0 || ci_profile->max_tightening_rounds < 0)
    throw std::runtime_error("ToppraParameterization, verification samples and tightening rounds must not be "
                             "negative!");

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

  // The limits as given
  auto problem = std::make_shared<Problem>();
  Limits& limits = problem->limits;
  limits.velocity_lower = velocity_limits.col(0) * ci_profile->max_velocity_scaling_factor;
  limits.velocity_upper = velocity_limits.col(1) * ci_profile->max_velocity_scaling_factor;
  limits.acceleration_lower = acceleration_limits.col(0) * ci_profile->max_acceleration_scaling_factor;
  limits.acceleration_upper = acceleration_limits.col(1) * ci_profile->max_acceleration_scaling_factor;

  const std::array<std::pair<Limit, double TcpLimits::*>, 4> tool_limits = {
    { { TCP_TRANSLATIONAL_VELOCITY, &TcpLimits::translational_velocity },
      { TCP_ROTATIONAL_VELOCITY, &TcpLimits::rotational_velocity },
      { TCP_TRANSLATIONAL_ACCELERATION, &TcpLimits::translational_acceleration },
      { TCP_ROTATIONAL_ACCELERATION, &TcpLimits::rotational_acceleration } }
  };
  for (const auto& [limit, member] : tool_limits)
    if (isLimited(segment_limits, member))
      limits.tool[limit] = limitAlongPath(abscissae, segment_limits, member);

  // The Jacobian of the tool center point is needed only when a limit concerns it
  std::unique_ptr<Tcp> tcp;
  if (limits.hasToolLimit())
    tcp = std::make_unique<Tcp>(Tcp{ jg, manip_info.tcp_frame, env.findTCPOffset(manip_info).translation() });

  // The dynamics of the group, built from the scene graph, when the torque is limited
  std::unique_ptr<Dynamics> dynamics;
  if (ci_profile->limit_torque)
  {
    dynamics = createDynamics(*ci_profile, env, *jg, manip_info, limits);
    if (!dynamics)
      return false;
  }

  // The path at the grid points, evaluated once for all constraints and all rounds
  std::vector<Eigen::Index> waypoint_index;
  const toppra::Vector grid = createGrid(abscissae, ci_profile->max_grid_step, waypoint_index);
  const Eigen::Index num_grid = grid.size();
  problem->grid.reserve(static_cast<std::size_t>(num_grid));
  for (Eigen::Index k = 0; k < num_grid; ++k)
    problem->grid.push_back(samplePath(*path, tcp.get(), dynamics.get(), grid[k]));
  for (Eigen::VectorXd& factors : problem->tightening)
    factors = Eigen::VectorXd::Ones(num_grid);

  toppra::LinearConstraintPtrs constraints;
  constraints.push_back(std::make_shared<JointVelocityBounds>(problem));
  constraints.push_back(std::make_shared<JointAccelerationBounds>(problem));
  if (dynamics)
    constraints.push_back(std::make_shared<JointTorqueBounds>(problem));
  for (const bool translational : { true, false })
  {
    if (limits.tool[translational ? TCP_TRANSLATIONAL_VELOCITY : TCP_ROTATIONAL_VELOCITY])
      constraints.push_back(std::make_shared<TcpVelocityNorm>(problem, translational));

    if (limits.tool[translational ? TCP_TRANSLATIONAL_ACCELERATION : TCP_ROTATIONAL_ACCELERATION])
      constraints.push_back(std::make_shared<TcpAccelerationNorm>(
          problem, translational, ci_profile->cartesian_acceleration_polygon_sides));
  }

  // Solve for the squared path velocity at the grid points, starting and ending at rest. Then check the limits
  // along the whole motion; where one is exceeded between grid points, tighten it there and solve again.
  toppra::Vector squared_velocity;
  Verification worst;
  for (int round = 0;; ++round)
  {
    toppra::algorithm::TOPPRA algorithm(constraints, path);
    algorithm.setGridpoints(grid);
    const toppra::ReturnCode return_code = algorithm.computePathParametrization(0, 0);
    if (return_code != toppra::ReturnCode::OK)
    {
      TESSERACT_LOG_ERROR("ToppraParameterization: unable to parameterize trajectory, toppra return code {}.",
                          static_cast<int>(return_code));
      return false;
    }
    squared_velocity = algorithm.getParameterizationData().parametrization.cwiseMax(0.0);

    worst = verifyAndTighten(*problem,
                             *path,
                             tcp.get(),
                             dynamics.get(),
                             squared_velocity,
                             ci_profile->verification_samples,
                             ci_profile->limit_tolerance);
    report.worst_limit_ratio = worst.ratio;
    report.worst_limit = LIMIT_NAMES[worst.limit];
    report.tightening_rounds = round;

    if (worst.ratio <= 1.0 + ci_profile->limit_tolerance)
      break;

    if (round == ci_profile->max_tightening_rounds)
    {
      if (ci_profile->allow_best_effort)
      {
        TESSERACT_LOG_WARN("ToppraParameterization: the {} is used {} times over after {} rounds of tightening. The "
                           "trajectory is returned because best effort is allowed.",
                           report.worst_limit,
                           worst.ratio,
                           round);
        break;
      }

      TESSERACT_LOG_ERROR("ToppraParameterization: the {} is used {} times over after {} rounds of tightening, "
                          "more than the allowed {}.",
                          report.worst_limit,
                          worst.ratio,
                          round,
                          1.0 + ci_profile->limit_tolerance);
      return false;
    }
  }

  // Between grid points the path acceleration is constant, which gives the time of each interval in closed form
  const Eigen::VectorXd path_velocity = squared_velocity.cwiseSqrt();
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

    const PathSample& sample = problem->grid[static_cast<std::size_t>(k)];
    velocities[i] = sample.tangent * path_velocity[k];
    accelerations[i] = (sample.curvature * squared_velocity[k]) + (sample.tangent * path_acceleration);
    times[i] = time[k];
  }

  for (Eigen::Index i = 0; i < trajectory.size(); ++i)
  {
    const std::size_t point = mapping[static_cast<std::size_t>(i)];
    trajectory.setData(i, velocities[point], accelerations[point], times[point]);
  }

  return true;
}

}  // namespace

ToppraParameterization::ToppraParameterization(std::string name) : TimeParameterization(std::move(name)) {}

bool ToppraParameterization::compute(tesseract::command_language::CompositeInstruction& composite_instruction,
                                     const tesseract::environment::Environment& env,
                                     const tesseract::common::ProfileDictionary& profiles) const
{
  return computeWithReport(composite_instruction, env, profiles).success;
}

ToppraParameterizationReport
ToppraParameterization::computeWithReport(tesseract::command_language::CompositeInstruction& composite_instruction,
                                          const tesseract::environment::Environment& env,
                                          const tesseract::common::ProfileDictionary& profiles) const
{
  ToppraParameterizationReport report;
  report.success = parameterize(composite_instruction, env, profiles, name_, report);
  return report;
}

}  // namespace tesseract::time_parameterization
