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
#include <stdexcept>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include "toppra_internal.h"

#include <tesseract/common/kinematic_limits.h>
#include <tesseract/common/logging.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>

namespace tesseract::time_parameterization::toppra_internal
{
namespace
{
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

}  // namespace
}  // namespace tesseract::time_parameterization::toppra_internal

namespace tesseract::time_parameterization
{
namespace toppra_internal
{
Preparation prepareMotion(tesseract::command_language::CompositeInstruction& composite_instruction,
                          const tesseract::environment::Environment& env,
                          const tesseract::common::ProfileDictionary& profiles,
                          const std::string& name,
                          unsigned degree,
                          bool with_jerk,
                          PreparedMotion& motion)
{
  motion.flattened = composite_instruction.flatten(tesseract::command_language::moveFilter);
  if (motion.flattened.empty())
    return Preparation::DONE;

  const tesseract::common::ManipulatorInfo manip_info = composite_instruction.getManipulatorInfo();
  auto jg = env.getJointGroup(manip_info.manipulator);
  const tesseract::common::KinematicLimits kinematic_limits = jg->getLimits();
  Eigen::MatrixX2d velocity_limits{ kinematic_limits.velocity_limits };
  Eigen::MatrixX2d acceleration_limits{ kinematic_limits.acceleration_limits };
  Eigen::MatrixX2d jerk_limits{ kinematic_limits.jerk_limits };

  auto ci_profile = profiles.getProfile<ToppraCompositeProfile>(
      name, composite_instruction.getProfile(name), std::make_shared<ToppraCompositeProfile>());

  if (!ci_profile)
    throw std::runtime_error("ToppraParameterization: Invalid composite profile");
  motion.profile = ci_profile;

  if (ci_profile->override_limits)
  {
    velocity_limits = ci_profile->velocity_limits;
    acceleration_limits = ci_profile->acceleration_limits;
    jerk_limits = ci_profile->jerk_limits;
  }

  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (!((ci_profile->max_velocity_scaling_factor > 0.0) && (ci_profile->max_velocity_scaling_factor <= 1.0)))
    throw std::runtime_error("ToppraParameterization, velocity scale factor must be in (0, 1]!");

  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (!((ci_profile->max_acceleration_scaling_factor > 0.0) && (ci_profile->max_acceleration_scaling_factor <= 1.0)))
    throw std::runtime_error("ToppraParameterization, acceleration scale factor must be in (0, 1]!");

  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (with_jerk && !((ci_profile->max_jerk_scaling_factor > 0.0) && (ci_profile->max_jerk_scaling_factor <= 1.0)))
    throw std::runtime_error("ToppraParameterization, jerk scale factor must be in (0, 1]!");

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
    return Preparation::FAILED;
  }

  if (with_jerk && jerk_limits.rows() != num_joints)
  {
    TESSERACT_LOG_ERROR("ToppraParameterization: jerk limits must have one row per joint");
    return Preparation::FAILED;
  }

  motion.trajectory = std::make_unique<InstructionsTrajectory>(motion.flattened);
  InstructionsTrajectory& trajectory = *motion.trajectory;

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
        motion.flattened[static_cast<std::size_t>(index)].get().as<tesseract::command_language::MoveInstructionPoly>();
    auto move_profile = profiles.getProfile<ToppraMoveProfile>(name, mi.getProfile(name));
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
  std::vector<Eigen::VectorXd>& points = motion.points;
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

    motion.mapping.push_back(points.size() - 1);
  }

  if (points.size() == 1)
  {
    TESSERACT_LOG_DEBUG("Trajectory is parameterized with 0.0 dynamics since it only contains a single distinct "
                        "waypoint.");
    for (Eigen::Index i = 0; i < trajectory.size(); ++i)
      trajectory.setData(i, Eigen::VectorXd::Zero(num_joints), Eigen::VectorXd::Zero(num_joints), 0);
    return Preparation::DONE;
  }

  // The path: a spline through the waypoints over their cumulative joint-space chord length
  Eigen::VectorXd& abscissae = motion.abscissae;
  abscissae.resize(static_cast<Eigen::Index>(points.size()));
  abscissae[0] = 0;
  for (std::size_t i = 1; i < points.size(); ++i)
    abscissae[static_cast<Eigen::Index>(i)] =
        abscissae[static_cast<Eigen::Index>(i) - 1] + (points[i] - points[i - 1]).norm();

  motion.path = std::make_shared<SplinePath>(points, abscissae, degree);

  const double deviation = motion.path->maxDeviationFromPolyline(points);
  if (deviation > ci_profile->max_path_deviation)
  {
    TESSERACT_LOG_ERROR("ToppraParameterization: the spline through the waypoints strays {} rad from the straight "
                        "segments between them, more than the allowed {} rad. The waypoints are too sparse to "
                        "parameterize as given.",
                        deviation,
                        ci_profile->max_path_deviation);
    return Preparation::FAILED;
  }

  // The limits as given
  motion.problem = std::make_shared<Problem>();
  Problem& problem = *motion.problem;
  Limits& limits = problem.limits;
  limits.velocity_lower = velocity_limits.col(0) * ci_profile->max_velocity_scaling_factor;
  limits.velocity_upper = velocity_limits.col(1) * ci_profile->max_velocity_scaling_factor;
  limits.acceleration_lower = acceleration_limits.col(0) * ci_profile->max_acceleration_scaling_factor;
  limits.acceleration_upper = acceleration_limits.col(1) * ci_profile->max_acceleration_scaling_factor;
  if (with_jerk)
  {
    limits.jerk_lower = jerk_limits.col(0) * ci_profile->max_jerk_scaling_factor;
    limits.jerk_upper = jerk_limits.col(1) * ci_profile->max_jerk_scaling_factor;
  }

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
  if (limits.hasToolLimit())
    motion.tcp = std::make_unique<Tcp>(Tcp{ jg, manip_info.tcp_frame, env.findTCPOffset(manip_info).translation() });

  // The path at the grid points, evaluated once for all constraints and all rounds
  motion.grid = createGrid(abscissae, ci_profile->max_grid_step, motion.waypoint_index);
  const Eigen::Index num_grid = motion.grid.size();
  problem.grid.reserve(static_cast<std::size_t>(num_grid));
  for (Eigen::Index k = 0; k < num_grid; ++k)
    problem.grid.push_back(samplePath(*motion.path, motion.tcp.get(), motion.grid[k]));
  for (Eigen::VectorXd& factors : problem.tightening)
    factors = Eigen::VectorXd::Ones(num_grid);

  return Preparation::READY;
}

bool solveToppra(PreparedMotion& motion,
                 ToppraParameterizationReport& report,
                 toppra::Vector& squared_velocity,
                 bool verify)
{
  const ToppraCompositeProfile& profile = *motion.profile;
  const Limits& limits = motion.problem->limits;

  toppra::LinearConstraintPtrs constraints;
  constraints.push_back(std::make_shared<JointVelocityBounds>(motion.problem));
  constraints.push_back(std::make_shared<JointAccelerationBounds>(motion.problem));
  for (const bool translational : { true, false })
  {
    if (limits.tool[translational ? TCP_TRANSLATIONAL_VELOCITY : TCP_ROTATIONAL_VELOCITY])
      constraints.push_back(std::make_shared<TcpVelocityNorm>(motion.problem, translational));

    if (limits.tool[translational ? TCP_TRANSLATIONAL_ACCELERATION : TCP_ROTATIONAL_ACCELERATION])
      constraints.push_back(std::make_shared<TcpAccelerationNorm>(
          motion.problem, translational, profile.cartesian_acceleration_polygon_sides));
  }

  // Solve for the squared path velocity at the grid points, starting and ending at rest. Then check the limits
  // along the whole motion; where one is exceeded between grid points, tighten it there and solve again.
  for (int round = 0;; ++round)
  {
    toppra::algorithm::TOPPRA algorithm(constraints, motion.path);
    algorithm.setGridpoints(motion.grid);
    const toppra::ReturnCode return_code = algorithm.computePathParametrization(0, 0);
    if (return_code != toppra::ReturnCode::OK)
    {
      TESSERACT_LOG_ERROR("ToppraParameterization: unable to parameterize trajectory, toppra return code {}.",
                          static_cast<int>(return_code));
      return false;
    }
    squared_velocity = algorithm.getParameterizationData().parametrization.cwiseMax(0.0);
    if (!verify)
      return true;

    const Verification worst = verifyAndTighten(*motion.problem,
                                                *motion.path,
                                                motion.tcp.get(),
                                                squared_velocity,
                                                profile.verification_samples,
                                                profile.limit_tolerance);
    report.worst_limit_ratio = worst.ratio;
    report.worst_limit = LIMIT_NAMES[worst.limit];
    report.tightening_rounds = round;

    if (worst.ratio <= 1.0 + profile.limit_tolerance)
      return true;

    if (round == profile.max_tightening_rounds)
    {
      if (profile.allow_best_effort)
      {
        TESSERACT_LOG_WARN("ToppraParameterization: the {} is used {} times over after {} rounds of tightening. The "
                           "trajectory is returned because best effort is allowed.",
                           report.worst_limit,
                           worst.ratio,
                           round);
        return true;
      }

      TESSERACT_LOG_ERROR("ToppraParameterization: the {} is used {} times over after {} rounds of tightening, "
                          "more than the allowed {}.",
                          report.worst_limit,
                          worst.ratio,
                          round,
                          1.0 + profile.limit_tolerance);
      return false;
    }
  }
}

bool writeToppraSolution(PreparedMotion& motion, const toppra::Vector& squared_velocity)
{
  const toppra::Vector& grid = motion.grid;
  const Eigen::Index num_grid = grid.size();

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

  // Write the dynamics of each distinct waypoint
  const std::size_t num_points = motion.points.size();
  std::vector<Eigen::VectorXd> velocities(num_points);
  std::vector<Eigen::VectorXd> accelerations(num_points);
  std::vector<double> times(num_points);
  for (std::size_t i = 0; i < num_points; ++i)
  {
    const Eigen::Index k = motion.waypoint_index[i];
    double path_acceleration{ 0 };
    if (k == 0)
      path_acceleration = interval_acceleration(0);
    else if (k == num_grid - 1)
      path_acceleration = interval_acceleration(num_grid - 2);
    else
      path_acceleration = 0.5 * (interval_acceleration(k - 1) + interval_acceleration(k));

    const PathSample& sample = motion.problem->grid[static_cast<std::size_t>(k)];
    velocities[i] = sample.tangent * path_velocity[k];
    accelerations[i] = (sample.curvature * squared_velocity[k]) + (sample.tangent * path_acceleration);
    times[i] = time[k];
  }

  writeWaypoints(motion, velocities, accelerations, times);
  return true;
}

void writeWaypoints(PreparedMotion& motion,
                    const std::vector<Eigen::VectorXd>& velocities,
                    const std::vector<Eigen::VectorXd>& accelerations,
                    const std::vector<double>& times)
{
  for (Eigen::Index i = 0; i < motion.trajectory->size(); ++i)
  {
    const std::size_t point = motion.mapping[static_cast<std::size_t>(i)];
    motion.trajectory->setData(i, velocities[point], accelerations[point], times[point]);
  }
}

}  // namespace toppra_internal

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
  using namespace toppra_internal;
  ToppraParameterizationReport report;
  PreparedMotion motion;
  switch (prepareMotion(composite_instruction, env, profiles, name_, 3, false, motion))
  {
    case Preparation::DONE:
      report.success = true;
      return report;
    case Preparation::FAILED:
      return report;
    case Preparation::READY:
      break;
  }

  toppra::Vector squared_velocity;
  report.success = solveToppra(motion, report, squared_velocity, true) && writeToppraSolution(motion, squared_velocity);
  return report;
}

}  // namespace tesseract::time_parameterization
