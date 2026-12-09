/**
 * @file toppra_jerk_parameterization.cpp
 * @brief Jerk-limited time-optimal path parameterization along the given waypoints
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
#include <unsupported/Eigen/Splines>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include "toppra_internal.h"

#include <tesseract/time_parameterization/toppra/toppra_jerk_parameterization.h>
#include <tesseract/time_parameterization/toppra/jerk_sqp.h>

#include <tesseract/common/logging.h>

namespace tesseract::time_parameterization
{
namespace
{
using namespace toppra_internal;
using Spline = Eigen::Spline<double, 1>;

constexpr double INF = std::numeric_limits<double>::infinity();

/** @brief True if the jerk limit of some joint can bind: a finite limit below the binding ratio times acceleration */
bool jerkBinds(const Limits& limits, double binding_ratio)
{
  for (Eigen::Index j = 0; j < limits.jerk_upper.size(); ++j)
  {
    const double jerk = std::min(-limits.jerk_lower[j], limits.jerk_upper[j]);
    const double acceleration = std::max(-limits.acceleration_lower[j], limits.acceleration_upper[j]);
    if (std::isfinite(jerk) && jerk < binding_ratio * acceleration)
      return true;
  }
  return false;
}

/** @brief The fastest motion from rest to a path speed: jerk at its limit, then acceleration at its limit if reached */
struct Launch
{
  double jerk{ 0 };
  /** @brief The end of the phase of constant jerk */
  double ramp_time{ 0 };
  double ramp_distance{ 0 };
  double ramp_speed{ 0 };
  /** @brief The path acceleration at the end, which is also that of the phase of constant acceleration if any */
  double acceleration{ 0 };
  double time{ 0 };
  double distance{ 0 };

  Launch() = default;
  Launch(double speed, double jerk_limit, double acceleration_limit) : jerk(jerk_limit)
  {
    const double peak = std::sqrt(2.0 * speed * jerk);
    acceleration = std::min(peak, acceleration_limit);
    ramp_time = acceleration / jerk;
    ramp_speed = 0.5 * acceleration * ramp_time;
    ramp_distance = jerk * std::pow(ramp_time, 3) / 6.0;  // NOLINT(cppcoreguidelines-prefer-member-initializer)
    const double constant = (speed - ramp_speed) / acceleration;
    time = ramp_time + constant;
    distance = ramp_distance + (ramp_speed * constant) + (0.5 * acceleration * constant * constant);
  }

  /** @brief The time, path speed and path acceleration after a distance from rest */
  std::array<double, 3> at(double s) const
  {
    if (s <= ramp_distance)
    {
      const double t = std::cbrt(6.0 * std::max(s, 0.0) / jerk);
      return { t, 0.5 * jerk * t * t, jerk * t };
    }
    const double t = (-ramp_speed + std::sqrt((ramp_speed * ramp_speed) + (2.0 * acceleration * (s - ramp_distance)))) /
                     acceleration;
    return { ramp_time + t, ramp_speed + (acceleration * t), acceleration };
  }
};

/**
 * @brief The launch at the start of the path, or the landing at its end, which is a launch backwards in time
 * @details The joint jerk is q' s''' + 3 q'' s' s'' + q''' s'^3 and the joint acceleration q' s'' + q'' s'^2. During
 * the launch the path speed s' stays below the creep speed, so the terms of the curvature of the path are bounded by
 * their values there, and what the limit leaves of them bounds the path jerk and the path acceleration. Joints
 * without a jerk limit do not bound the path jerk; without any bound there is no launch.
 */
std::optional<Launch> endLaunch(const Limits& limits, const PathSample& sample, double speed, bool landing)
{
  // The path acceleration first: the joint accelerations, and the curvature term of the joint jerks
  double acceleration = INF;
  for (Eigen::Index j = 0; j < sample.tangent.size(); ++j)
  {
    const double tangent = sample.tangent[j];
    const double curvature = std::abs(sample.curvature[j]);
    const double third = std::abs(sample.third[j]);
    // The path acceleration is positive in a launch and negative in a landing
    const bool upper = (tangent > 0.0) != landing;
    if (tangent != 0.0)
      acceleration = std::min(
          acceleration,
          ((upper ? limits.acceleration_upper[j] : -limits.acceleration_lower[j]) - (curvature * speed * speed)) /
              std::abs(tangent));
    const double jerk_limit = std::min(limits.jerk_upper[j], -limits.jerk_lower[j]);
    if (curvature > 0.0 && std::isfinite(jerk_limit))
      acceleration =
          std::min(acceleration, 0.5 * (jerk_limit - (third * std::pow(speed, 3))) / (3.0 * curvature * speed));
  }

  // Then the path jerk, from what the curvature terms leave of the joint jerk limits
  double jerk = INF;
  for (Eigen::Index j = 0; j < sample.tangent.size(); ++j)
  {
    const double tangent = sample.tangent[j];
    if (tangent == 0.0)
      continue;
    // The path jerk is positive in both: the acceleration rises from zero, or the deceleration falls to zero
    const double limit = tangent > 0.0 ? limits.jerk_upper[j] : -limits.jerk_lower[j];
    const double curvature_terms =
        (3.0 * std::abs(sample.curvature[j]) * speed * acceleration) + (std::abs(sample.third[j]) * std::pow(speed, 3));
    jerk = std::min(jerk, (limit - curvature_terms) / std::abs(tangent));
  }
  if (!std::isfinite(jerk) || !(jerk > 0.0) || !(acceleration > 0.0) || !std::isfinite(acceleration))
    return std::nullopt;
  return Launch(speed, jerk, acceleration);
}

/**
 * @brief The stretch of path between the launch and the landing, which the quadratic programmes cover, sampled at
 * its grid points and halfway between them
 * @details The motion leaves rest under its jerk limit in closed form and reaches the creep speed, where x is
 * min_value, a short distance along the path; the landing mirrors it. In between, x is a cubic B-spline over the
 * grid of the motion, with the ends of the stretch as its first and last knot.
 */
struct Stretch
{
  Problem problem;
  Eigen::VectorXd grid;
  std::vector<PathSample> midpoints;
  std::optional<Launch> launch;
  std::optional<Launch> landing;
};

/** @brief The stretch of a motion, or nothing if the launch and the landing leave no room for it */
std::optional<Stretch> createStretch(const PreparedMotion& motion, double min_value)
{
  Stretch stretch;
  const Problem& full = *motion.problem;
  const double speed = std::sqrt(min_value);
  stretch.launch = endLaunch(full.limits, full.grid.front(), speed, false);
  stretch.landing = endLaunch(full.limits, full.grid.back(), speed, true);

  const double length = motion.grid[motion.grid.size() - 1];
  const double begin = stretch.launch ? stretch.launch->distance : 0.0;
  const double end = length - (stretch.landing ? stretch.landing->distance : 0.0);
  // Grid points closer than this to the ends of the stretch are dropped, so that no interval is degenerate
  const double margin = 1e-3 * (motion.grid[1] - motion.grid[0]);
  if (!(end - begin > 4.0 * margin))
    return std::nullopt;

  std::vector<double> grid{ begin };
  for (Eigen::Index k = 1; k + 1 < motion.grid.size(); ++k)
    if (motion.grid[k] > begin + margin && motion.grid[k] < end - margin)
      grid.push_back(motion.grid[k]);
  grid.push_back(end);
  if (grid.size() == 2)
    grid.insert(grid.begin() + 1, 0.5 * (begin + end));
  stretch.grid = Eigen::Map<const Eigen::VectorXd>(grid.data(), static_cast<Eigen::Index>(grid.size()));

  stretch.problem.limits = full.limits;
  for (const double s : grid)
    stretch.problem.grid.push_back(samplePath(*motion.path, motion.tcp.get(), s));
  for (std::size_t k = 0; k + 1 < grid.size(); ++k)
    stretch.midpoints.push_back(samplePath(*motion.path, motion.tcp.get(), 0.5 * (grid[k] + grid[k + 1])));
  for (Eigen::VectorXd& factors : stretch.problem.tightening)
    factors = Eigen::VectorXd::Ones(stretch.grid.size());
  return stretch;
}

/**
 * @brief The limits at the grid points, and the acceleration limits halfway between them too, tightened, as rows of
 * the quadratic programmes
 * @details Between two knots the B-spline has freedom that the knots do not see: control points that alternate
 * about their mean leave x' at the knots unchanged and swing it between them, so the acceleration needs the
 * midpoints. Velocity and jerk rows at the midpoints would nearly repeat those at the knots on fine grids, which
 * leaves the programme degenerate; the verification along the motion covers them instead, except for the jerk in
 * the first and the last interval, where x grows from the creep value by a large factor.
 */
JerkSqpProblem buildProblem(const Stretch& stretch, int sides, double min_value)
{
  const Problem& problem = stretch.problem;
  const Limits& limits = problem.limits;
  const auto num_grid = static_cast<Eigen::Index>(problem.grid.size());
  const double half_angle = M_PI / static_cast<double>(sides);

  JerkSqpProblem qp;
  qp.min_value = min_value;
  qp.grid = stretch.grid;
  qp.upper = Eigen::VectorXd::Constant(num_grid, INF);

  // A site is a grid point or a midpoint, which carries the acceleration limits only, and in the first and the last
  // interval the jerk limits too: next to the creep speed sqrt(x) grows fast across an interval
  auto add_site = [&](const PathSample& sample, Eigen::Index k, bool midpoint) {
    auto factor = [&](Limit limit) {
      return midpoint ? std::min(problem.tightening[limit][k], problem.tightening[limit][k + 1]) :
                        problem.tightening[limit][k];
    };
    auto tool_limit = [&](Limit limit) { return limits.tool[limit](sample.position) * factor(limit); };
    auto bound = [&](double limit, double rate) {
      if (!midpoint && rate != 0.0)
        qp.upper[k] = std::min(qp.upper[k], std::pow(limit / rate, 2));
    };

    for (Eigen::Index j = 0; j < sample.tangent.size(); ++j)
    {
      // Velocity: q' sqrt(x) within its bounds
      const double tangent = sample.tangent[j];
      if (tangent > 0.0)
        bound(limits.velocity_upper[j] * factor(JOINT_VELOCITY), tangent);
      else if (tangent < 0.0)
        bound(limits.velocity_lower[j] * factor(JOINT_VELOCITY), tangent);

      // Acceleration: q'' x + q' x' / 2
      if (tangent != 0.0 || sample.curvature[j] != 0.0)
        qp.linear.push_back({ sample.position,
                              sample.curvature[j],
                              0.5 * tangent,
                              0.0,
                              limits.acceleration_lower[j] * factor(JOINT_ACCELERATION),
                              limits.acceleration_upper[j] * factor(JOINT_ACCELERATION) });

      // Jerk: sqrt(x) (q''' x + 3/2 q'' x' + 1/2 q' x''). A row without coefficients would only cap the growth of x.
      if ((midpoint && k != 0 && k != num_grid - 2) ||
          (tangent == 0.0 && sample.curvature[j] == 0.0 && sample.third[j] == 0.0))
        continue;
      const double jerk_factor = factor(JOINT_JERK);
      if (std::isfinite(limits.jerk_upper[j]))
        qp.jerk.push_back({ sample.position,
                            sample.third[j],
                            1.5 * sample.curvature[j],
                            0.5 * tangent,
                            limits.jerk_upper[j] * jerk_factor });
      if (std::isfinite(limits.jerk_lower[j]))
        qp.jerk.push_back({ sample.position,
                            -sample.third[j],
                            -1.5 * sample.curvature[j],
                            -0.5 * tangent,
                            -limits.jerk_lower[j] * jerk_factor });
    }

    for (const bool translational : { true, false })
    {
      const Eigen::Vector3d first = translational ? sample.twist.head<3>() : sample.twist.tail<3>();
      const Limit velocity = translational ? TCP_TRANSLATIONAL_VELOCITY : TCP_ROTATIONAL_VELOCITY;
      if (limits.tool[velocity])
        bound(tool_limit(velocity), first.norm());

      // The acceleration polygon of TcpAccelerationNorm, with the path acceleration x' / 2
      const Limit acceleration = translational ? TCP_TRANSLATIONAL_ACCELERATION : TCP_ROTATIONAL_ACCELERATION;
      if (!limits.tool[acceleration])
        continue;
      const Eigen::Vector3d second =
          translational ? sample.twist_derivative.head<3>() : sample.twist_derivative.tail<3>();
      const double first_norm = first.norm();
      double along = 0;
      Eigen::Vector3d across = second;
      if (first_norm > 0.0)
      {
        const Eigen::Vector3d direction = first / first_norm;
        along = second.dot(direction);
        across -= along * direction;
      }
      const double scale = 1.0 / tool_limit(acceleration);
      for (int side = 0; side < sides; ++side)
      {
        const double angle = static_cast<double>((2 * side) + 1) * half_angle;
        qp.linear.push_back({ sample.position,
                              scale * ((std::cos(angle) * across.norm()) + (std::sin(angle) * along)),
                              scale * std::sin(angle) * first_norm * 0.5,
                              0.0,
                              -INF,
                              std::cos(half_angle) });
      }
    }
  };

  for (Eigen::Index k = 0; k < num_grid; ++k)
  {
    add_site(problem.grid[static_cast<std::size_t>(k)], k, false);
    if (k + 1 < num_grid)
      add_site(stretch.midpoints[static_cast<std::size_t>(k)], k, true);
  }

  // Take over from the launch, and hand over to the landing, at their acceleration
  if (stretch.launch)
    qp.start_slope = 2.0 * stretch.launch->acceleration;
  if (stretch.landing)
    qp.end_slope = -2.0 * stretch.landing->acceleration;
  return qp;
}

/** @brief The squared path velocity as an Eigen spline */
Spline toSpline(const JerkSqpResult& result)
{
  return { result.knots.transpose().array(), result.control_points.transpose() };
}

/**
 * @brief Checks every limit, jerk included, along the stretch and tightens the limits around the places where one is
 * exceeded, as verifyAndTighten does for the toppra solution
 */
Verification verifyAndTightenJerk(Stretch& stretch,
                                  const PreparedMotion& motion,
                                  const Spline& spline,
                                  int samples_per_interval,
                                  double tolerance)
{
  Problem& problem = stretch.problem;
  const auto num_grid = static_cast<Eigen::Index>(problem.grid.size());

  std::array<Eigen::VectorXd, NUM_LIMITS> round;
  for (Eigen::VectorXd& factors : round)
    factors = Eigen::VectorXd::Ones(num_grid);

  auto ratios_at = [&](const PathSample& sample) {
    const auto derivatives = spline.derivatives(sample.position, 2);
    const double x = derivatives(0, 0);
    std::array<double, NUM_LIMITS> ratios = limitRatios(problem.limits, sample, x, 0.5 * derivatives(0, 1));
    ratios[JOINT_JERK] = jerkRatio(problem.limits, sample, x, derivatives(0, 1), derivatives(0, 2));
    return ratios;
  };

  Verification worst;
  for (Eigen::Index k = 0; k + 1 < num_grid; ++k)
  {
    const PathSample& begin = problem.grid[static_cast<std::size_t>(k)];
    const PathSample& end = problem.grid[static_cast<std::size_t>(k) + 1];
    const double length = end.position - begin.position;

    std::array<double, NUM_LIMITS> interval = ratios_at(begin);
    auto merge = [&interval](const std::array<double, NUM_LIMITS>& ratios) {
      for (std::size_t limit = 0; limit < NUM_LIMITS; ++limit)
        interval[limit] = std::max(interval[limit], ratios[limit]);
    };
    merge(ratios_at(end));
    for (int n = 1; n <= samples_per_interval; ++n)
    {
      const double offset = length * static_cast<double>(n) / static_cast<double>(samples_per_interval + 1);
      merge(ratios_at(samplePath(*motion.path, motion.tcp.get(), begin.position + offset)));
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

/** @brief The time to traverse [a, b] at the squared path velocity of the spline, by Gauss-Legendre quadrature */
double traversalTime(const Spline& spline, double a, double b, double min_value)
{
  // Eight points: exact for polynomials of degree 15, ample for x^(-1/2) of a cubic bounded away from zero
  static const std::array<double, 4> nodes = {
    0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363
  };
  static const std::array<double, 4> weights = {
    0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763
  };
  const double middle = 0.5 * (a + b);
  const double half = 0.5 * (b - a);
  double sum = 0;
  for (std::size_t i = 0; i < nodes.size(); ++i)
    for (const double sign : { -1.0, 1.0 })
      sum += weights.at(i) / std::sqrt(std::max(spline(middle + (sign * half * nodes.at(i)))(0), 0.5 * min_value));
  return half * sum;
}

/** @brief Writes the launch, the stretch and the landing to the waypoints */
void writeJerkSolution(PreparedMotion& motion, const Stretch& stretch, const Spline& spline, double min_value)
{
  const Eigen::VectorXd& grid = stretch.grid;
  const Eigen::Index num_grid = grid.size();
  const double length = motion.grid[motion.grid.size() - 1];
  const double launch_time = stretch.launch ? stretch.launch->time : 0.0;

  // The time at each knot of the stretch, from the start of the motion
  Eigen::VectorXd time(num_grid);
  time[0] = launch_time;
  for (Eigen::Index k = 0; k + 1 < num_grid; ++k)
    time[k + 1] = time[k] + traversalTime(spline, grid[k], grid[k + 1], min_value);
  const double total = time[num_grid - 1] + (stretch.landing ? stretch.landing->time : 0.0);

  const std::size_t num_points = motion.points.size();
  std::vector<Eigen::VectorXd> velocities(num_points);
  std::vector<Eigen::VectorXd> accelerations(num_points);
  std::vector<double> times(num_points);
  for (std::size_t i = 0; i < num_points; ++i)
  {
    const PathSample& sample = motion.problem->grid[static_cast<std::size_t>(motion.waypoint_index[i])];
    const double s = sample.position;
    double path_velocity{ 0 };
    double path_acceleration{ 0 };
    if (i == 0 || i + 1 == num_points)
    {
      // At rest
      times[i] = (i == 0) ? 0.0 : total;
    }
    else if (s <= grid[0])
    {
      if (!stretch.launch.has_value())
        throw std::logic_error("ToppraJerkParameterization: a sample before the grid without a launch");
      const std::array<double, 3> state = stretch.launch->at(s);
      times[i] = state[0];
      path_velocity = state[1];
      path_acceleration = state[2];
    }
    else if (s >= grid[num_grid - 1])
    {
      if (!stretch.landing.has_value())
        throw std::logic_error("ToppraJerkParameterization: a sample after the grid without a landing");
      const std::array<double, 3> state = stretch.landing->at(length - s);
      times[i] = total - state[0];
      path_velocity = state[1];
      path_acceleration = -state[2];
    }
    else
    {
      const auto* after = std::upper_bound(grid.data(), grid.data() + num_grid, s);
      const auto k = static_cast<Eigen::Index>(after - grid.data()) - 1;
      times[i] = time[k] + traversalTime(spline, grid[k], s, min_value);
      const auto derivatives = spline.derivatives(s, 1);
      path_velocity = std::sqrt(std::max(derivatives(0, 0), 0.0));
      path_acceleration = 0.5 * derivatives(0, 1);
    }
    velocities[i] = sample.tangent * path_velocity;
    accelerations[i] = (sample.curvature * path_velocity * path_velocity) + (sample.tangent * path_acceleration);
  }

  writeWaypoints(motion, velocities, accelerations, times);
}
}  // namespace

ToppraJerkParameterization::ToppraJerkParameterization(std::string name) : TimeParameterization(std::move(name)) {}

bool ToppraJerkParameterization::compute(tesseract::command_language::CompositeInstruction& composite_instruction,
                                         const tesseract::environment::Environment& env,
                                         const tesseract::common::ProfileDictionary& profiles) const
{
  return computeWithReport(composite_instruction, env, profiles).success;
}

ToppraParameterizationReport
ToppraJerkParameterization::computeWithReport(tesseract::command_language::CompositeInstruction& composite_instruction,
                                              const tesseract::environment::Environment& env,
                                              const tesseract::common::ProfileDictionary& profiles) const
{
  ToppraParameterizationReport report;
  auto motion = std::make_unique<PreparedMotion>();
  switch (prepareMotion(composite_instruction, env, profiles, name_, 5, true, *motion))
  {
    case Preparation::DONE:
      report.success = true;
      return report;
    case Preparation::FAILED:
      return report;
    case Preparation::READY:
      break;
  }
  const ToppraCompositeProfile& profile = *motion->profile;
  if (profile.max_sqp_rounds < 1)
    throw std::runtime_error("ToppraJerkParameterization, max sqp rounds must be at least one!");

  const Limits& limits = motion->problem->limits;
  for (Eigen::Index j = 0; j < limits.jerk_upper.size(); ++j)
  {
    if (!(limits.jerk_lower[j] < 0.0) || !(limits.jerk_upper[j] > 0.0))
    {
      TESSERACT_LOG_ERROR("ToppraJerkParameterization: the jerk limits of every joint must be below zero and above "
                          "zero; infinite where there is none.");
      return report;
    }
  }

  toppra::Vector squared_velocity;
  if (!jerkBinds(limits, profile.jerk_binding_ratio))
  {
    // Jerk cannot bind: the acceleration-limited motion, on the path ToppraParameterization uses
    motion = std::make_unique<PreparedMotion>();
    if (prepareMotion(composite_instruction, env, profiles, name_, 3, false, *motion) != Preparation::READY)
      return report;
    report.success =
        solveToppra(*motion, report, squared_velocity, true) && writeToppraSolution(*motion, squared_velocity);
    return report;
  }
  report.jerk_limited = true;

  // The warm start: the acceleration-limited solution of toppra, which need not keep the jerk limits
  if (!solveToppra(*motion, report, squared_velocity, false))
    return report;
  for (Eigen::VectorXd& factors : motion->problem->tightening)
    factors.setOnes();

  constexpr double MIN_VALUE = 1e-3;
  std::optional<Stretch> stretch = createStretch(*motion, MIN_VALUE);
  if (!stretch)
  {
    TESSERACT_LOG_ERROR("ToppraJerkParameterization: the path is too short for a launch and a landing under the jerk "
                        "limits.");
    return report;
  }

  // The warm start on the knots of the stretch
  Eigen::VectorXd start(stretch->grid.size());
  for (Eigen::Index k = 0; k < start.size(); ++k)
  {
    const double s = stretch->grid[k];
    const auto* after = std::upper_bound(motion->grid.data(), motion->grid.data() + motion->grid.size(), s);
    const auto i = std::clamp<Eigen::Index>(
        static_cast<Eigen::Index>(after - motion->grid.data()) - 1, 0, motion->grid.size() - 2);
    const double fraction = (s - motion->grid[i]) / (motion->grid[i + 1] - motion->grid[i]);
    start[k] = ((1.0 - fraction) * squared_velocity[i]) + (fraction * squared_velocity[i + 1]);
  }

  JerkSqpSettings settings;
  settings.max_rounds = profile.max_sqp_rounds;
  JerkSqpResult result;
  for (int round = 0;; ++round)
  {
    const JerkSqpProblem problem = buildProblem(*stretch, profile.cartesian_acceleration_polygon_sides, MIN_VALUE);
    result = solveJerkSqp(problem, start, settings);
    report.sqp_rounds += result.rounds;
    report.solver_iterations += result.solver_iterations;
    if (!result.success)
    {
      TESSERACT_LOG_ERROR("ToppraJerkParameterization: the sequential quadratic programme failed: {}", result.message);
      return report;
    }

    const Verification worst = verifyAndTightenJerk(
        *stretch, *motion, toSpline(result), profile.verification_samples, profile.limit_tolerance);
    report.worst_limit_ratio = worst.ratio;
    report.worst_limit = LIMIT_NAMES[worst.limit];
    report.tightening_rounds = round;
    if (worst.ratio <= 1.0 + profile.limit_tolerance)
      break;

    if (round == profile.max_tightening_rounds)
    {
      if (profile.allow_best_effort)
      {
        TESSERACT_LOG_WARN("ToppraJerkParameterization: the {} is used {} times over after {} rounds of tightening. "
                           "The trajectory is returned because best effort is allowed.",
                           report.worst_limit,
                           worst.ratio,
                           round);
        break;
      }

      TESSERACT_LOG_ERROR("ToppraJerkParameterization: the {} is used {} times over after {} rounds of tightening, "
                          "more than the allowed {}.",
                          report.worst_limit,
                          worst.ratio,
                          round,
                          1.0 + profile.limit_tolerance);
      return report;
    }
    start = result.values;
  }

  writeJerkSolution(*motion, *stretch, toSpline(result), MIN_VALUE);
  report.success = true;
  return report;
}

}  // namespace tesseract::time_parameterization
