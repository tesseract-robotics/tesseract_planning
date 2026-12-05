/**
 * @file toppra_internal.h
 * @brief What the toppra and the jerk-limited parameterizations share: the path, the limits and their verification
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
#ifndef TESSERACT_TIME_PARAMETERIZATION_TOPPRA_INTERNAL_H
#define TESSERACT_TIME_PARAMETERIZATION_TOPPRA_INTERNAL_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <toppra/geometric_path.hpp>
#include <boost/math/tools/minima.hpp>
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/toppra/toppra_parameterization.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization_profiles.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>

#include <tesseract/common/interpolators.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/environment/environment.h>
#include <tesseract/command_language/composite_instruction.h>

/** @brief Internal to the toppra component; not installed */
namespace tesseract::time_parameterization::toppra_internal
{
/**
 * @brief The waypoints interpolated per joint by a spline over their cumulative joint-space chord length
 * @details Cubic for limits up to acceleration; quintic when jerk is limited, so that the third derivative is
 * continuous.
 */
class SplinePath : public toppra::GeometricPath
{
public:
  SplinePath(const std::vector<Eigen::VectorXd>& points, Eigen::VectorXd abscissae, unsigned degree = 3)
    : toppra::GeometricPath(static_cast<int>(points.front().size())), abscissae_(std::move(abscissae))
  {
    const auto num_points = static_cast<Eigen::Index>(points.size());
    Eigen::VectorXd values(num_points);
    splines_.reserve(static_cast<std::size_t>(dof()));
    for (Eigen::Index j = 0; j < dof(); ++j)
    {
      for (Eigen::Index i = 0; i < num_points; ++i)
        values[i] = points[static_cast<std::size_t>(i)][j];
      splines_.emplace_back(abscissae_, values, degree);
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
  JOINT_JERK,
  NUM_LIMITS
};

inline const std::array<const char*, NUM_LIMITS> LIMIT_NAMES = { "joint velocity",
                                                                 "joint acceleration",
                                                                 "translational velocity of the tool center point",
                                                                 "rotational velocity of the tool center point",
                                                                 "translational acceleration of the tool center point",
                                                                 "rotational acceleration of the tool center point",
                                                                 "joint jerk" };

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
inline LimitAlongPath limitAlongPath(const Eigen::VectorXd& abscissae,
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
inline bool isLimited(const std::vector<TcpLimits>& segment_limits, double TcpLimits::*member)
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
  /** @brief Empty unless jerk is limited */
  Eigen::VectorXd jerk_lower;
  Eigen::VectorXd jerk_upper;

  /** @brief The limits on the tool center point, empty where there is none anywhere along the path */
  std::array<LimitAlongPath, NUM_LIMITS> tool;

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

/** @brief What the limits need to know of the path at one position */
struct PathSample
{
  double position{ 0 };
  /** @brief The first, second and third derivative of the joint values along the path */
  Eigen::VectorXd tangent;
  Eigen::VectorXd curvature;
  Eigen::VectorXd third;
  /** @brief The derivative of the tool pose along the path, as a twist, and the derivative of that twist */
  Eigen::Matrix<double, 6, 1> twist{ Eigen::Matrix<double, 6, 1>::Zero() };
  Eigen::Matrix<double, 6, 1> twist_derivative{ Eigen::Matrix<double, 6, 1>::Zero() };
};

/**
 * @brief Evaluates the path at one position
 * @param tcp The tool center point, or null when no limit concerns it and its Jacobian is not needed
 */
inline PathSample samplePath(const toppra::GeometricPath& path, const Tcp* tcp, double s)
{
  PathSample sample;
  sample.position = s;
  sample.tangent = path.eval_single(s, 1);
  sample.curvature = path.eval_single(s, 2);
  sample.third = path.eval_single(s, 3);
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
inline double boundRatio(double value, double lower, double upper)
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
inline std::array<double, NUM_LIMITS> limitRatios(const Limits& limits, const PathSample& sample, double x, double u)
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
 * @brief How far the joint jerk limit is used at one position of the motion: one at the limit, zero if jerk is not
 * limited
 * @param x The squared path velocity there
 * @param dx The first derivative of the squared path velocity along the path
 * @param ddx The second derivative of the squared path velocity along the path
 */
inline double jerkRatio(const Limits& limits, const PathSample& sample, double x, double dx, double ddx)
{
  if (limits.jerk_upper.size() == 0)
    return 0.0;

  // The joint jerk is sqrt(x) (q''' x + 3/2 q'' x' + 1/2 q' x'')
  x = std::max(x, 0.0);
  const Eigen::VectorXd jerk =
      std::sqrt(x) * ((sample.third * x) + (1.5 * sample.curvature * dx) + (0.5 * sample.tangent * ddx));
  double ratio = 0;
  for (Eigen::Index j = 0; j < jerk.size(); ++j)
    ratio = std::max(ratio, boundRatio(jerk[j], limits.jerk_lower[j], limits.jerk_upper[j]));
  return ratio;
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
inline constexpr double REFINE_BAND = 0.05;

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
inline Verification verifyAndTighten(Problem& problem,
                                     const toppra::GeometricPath& path,
                                     const Tcp* tcp,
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
      return limitRatios(
          problem.limits, samplePath(path, tcp, begin.position + offset), squared_velocity[k] + (2.0 * u * offset), u);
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
inline toppra::Vector createGrid(const Eigen::VectorXd& abscissae,
                                 double max_step,
                                 std::vector<Eigen::Index>& waypoint_index)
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

/** @brief The motion to parameterize: the waypoints, the path through them and the limits, sampled on the grid */
struct PreparedMotion
{
  std::shared_ptr<const ToppraCompositeProfile> profile;
  std::vector<std::reference_wrapper<tesseract::command_language::InstructionPoly>> flattened;
  std::unique_ptr<InstructionsTrajectory> trajectory;

  /** @brief The distinct waypoints, and for each waypoint the index of the distinct one it maps to */
  std::vector<Eigen::VectorXd> points;
  std::vector<std::size_t> mapping;

  /** @brief The path position of each distinct waypoint, and its index on the grid */
  Eigen::VectorXd abscissae;
  std::vector<Eigen::Index> waypoint_index;

  std::shared_ptr<SplinePath> path;
  std::shared_ptr<Problem> problem;
  std::unique_ptr<Tcp> tcp;
  toppra::Vector grid;
};

/** @brief What preparing a motion led to */
enum class Preparation
{
  /** @brief The motion is ready to be solved */
  READY,
  /** @brief Nothing to solve: the waypoints are written already */
  DONE,
  /** @brief The motion cannot be parameterized as given */
  FAILED
};

/**
 * @brief Reads the profile and the limits, builds the path through the waypoints and samples it on the grid
 * @param degree The degree of the spline through the waypoints
 * @param with_jerk Read the joint jerk limits too
 */
Preparation prepareMotion(tesseract::command_language::CompositeInstruction& composite_instruction,
                          const tesseract::environment::Environment& env,
                          const tesseract::common::ProfileDictionary& profiles,
                          const std::string& name,
                          unsigned degree,
                          bool with_jerk,
                          PreparedMotion& motion);

/**
 * @brief Solves for the squared path velocity at the grid points under the limits up to acceleration with toppra
 * @param verify Check the limits along the motion and tighten them until they hold, or fail; otherwise solve once
 */
bool solveToppra(PreparedMotion& motion,
                 ToppraParameterizationReport& report,
                 toppra::Vector& squared_velocity,
                 bool verify);

/** @brief Writes a toppra solution, with constant path acceleration between grid points, to the waypoints */
bool writeToppraSolution(PreparedMotion& motion, const toppra::Vector& squared_velocity);

/** @brief Writes velocity, acceleration and time of each distinct waypoint to every waypoint that maps to it */
void writeWaypoints(PreparedMotion& motion,
                    const std::vector<Eigen::VectorXd>& velocities,
                    const std::vector<Eigen::VectorXd>& accelerations,
                    const std::vector<double>& times);

}  // namespace tesseract::time_parameterization::toppra_internal

#endif  // TESSERACT_TIME_PARAMETERIZATION_TOPPRA_INTERNAL_H
