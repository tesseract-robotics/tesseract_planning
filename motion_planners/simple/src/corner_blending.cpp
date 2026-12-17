/**
 * @file corner_blending.cpp
 * @brief Replaces the corners of a joint-space polyline by blends of bounded deviation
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
#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <string>
#include <unsupported/Eigen/Splines>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/simple/corner_blending.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/joint_waypoint_poly.h>
#include <tesseract/command_language/utils.h>

namespace tesseract::motion_planners
{
namespace
{
/** @brief Provides the B-spline basis of Eigen for control points of any dimension */
using Basis = Eigen::Spline<double, 1, BlendedPath::DEGREE>;

/** @brief Points closer than this are one point */
constexpr double DUPLICATE_TOLERANCE = 1e-12;

/** @brief Subdivisions of each knot span in the arc length table */
constexpr int ARC_LENGTH_SUBDIVISIONS = 32;
}  // namespace

BlendedPath::BlendedPath(const Eigen::Ref<const Eigen::MatrixXd>& waypoints,
                         const Eigen::Ref<const Eigen::VectorXd>& radii,
                         double min_corner_spacing)
{
  constexpr int p = DEGREE;
  if (waypoints.cols() != radii.size())
    throw std::invalid_argument("BlendedPath: " + std::to_string(waypoints.cols()) + " waypoints but " +
                                std::to_string(radii.size()) + " radii");
  if (!waypoints.allFinite() || !radii.allFinite())
    throw std::invalid_argument("BlendedPath: waypoints or radii contain NaN or Inf");
  if (radii.size() > 0 && radii.minCoeff() < 0)
    throw std::invalid_argument("BlendedPath: blend radii must not be negative");

  // Merge consecutive duplicates; a merged waypoint keeps the smallest of the radii
  std::vector<Eigen::Index> distinct_of(static_cast<std::size_t>(waypoints.cols()));
  std::vector<Eigen::Index> keep;
  std::vector<double> requested;
  for (Eigen::Index i = 0; i < waypoints.cols(); ++i)
  {
    if (keep.empty() || (waypoints.col(i) - waypoints.col(keep.back())).norm() > DUPLICATE_TOLERANCE)
    {
      keep.push_back(i);
      requested.push_back(radii(i));
    }
    else
    {
      requested.back() = std::min(requested.back(), radii(i));
    }
    distinct_of[static_cast<std::size_t>(i)] = static_cast<Eigen::Index>(keep.size()) - 1;
  }
  const auto m = static_cast<Eigen::Index>(keep.size());
  if (m < 2)
    throw std::invalid_argument("BlendedPath: need at least two distinct waypoints");

  polyline_.resize(waypoints.rows(), m);
  for (Eigen::Index d = 0; d < m; ++d)
    polyline_.col(d) = waypoints.col(keep[static_cast<std::size_t>(d)]);

  // Edges, and radii clamped to half of each adjacent edge so that adjacent blends do not overlap
  Eigen::VectorXd edge_length(m - 1);
  Eigen::MatrixXd direction(polyline_.rows(), m - 1);
  for (Eigen::Index j = 0; j < m - 1; ++j)
  {
    const Eigen::VectorXd delta = polyline_.col(j + 1) - polyline_.col(j);
    edge_length(j) = delta.norm();
    direction.col(j) = delta / edge_length(j);
  }
  length_ = edge_length.sum();

  Eigen::VectorXd r = Eigen::VectorXd::Zero(m);
  for (Eigen::Index d = 1; d < m - 1; ++d)
    r(d) = std::min({ requested[static_cast<std::size_t>(d)], edge_length(d - 1) / 2, edge_length(d) / 2 });

  // An edge shorter than min_corner_spacing keeps only the inner two extra points of each corner, so it holds no
  // straight span, unless an adjacent edge is short too. Then every corner keeps all of its extra points on at least
  // one side, and no window of degree + 1 control points reaches over three edges, which the deviation bound needs.
  const auto is_short = [&](Eigen::Index j) { return j >= 0 && j < m - 1 && edge_length(j) < min_corner_spacing; };
  const auto dropped = [&](Eigen::Index j) { return is_short(j) && !is_short(j - 1) && !is_short(j + 1); };

  // Control polygon: the polyline, with each blended corner replaced by its extra points at r / 4, r / 2, 3r / 4 and r
  // on both edges, each end repeated degree times, and each corner of radius zero repeated degree times so that the
  // curve passes through it
  std::vector<Eigen::VectorXd> ctrl;
  ctrl.reserve(static_cast<std::size_t>((m + 2) * (2 * p + 1)));
  std::vector<Eigen::Index> vertex_ctrl(static_cast<std::size_t>(m));
  const int own = p;
  for (int k = 0; k < p; ++k)
    ctrl.emplace_back(polyline_.col(0));
  vertex_ctrl[0] = 0;
  for (Eigen::Index j = 0; j < m - 1; ++j)
  {
    const Eigen::Index next = j + 1;
    const int placed = dropped(j) ? own / 2 : own;
    if (r(j) > 0)
    {
      for (int k = 1; k <= placed; ++k)
        ctrl.emplace_back(polyline_.col(j) + (r(j) * k / own) * direction.col(j));
    }
    if (r(next) > 0)
    {
      for (int k = placed; k >= 1; --k)
        ctrl.emplace_back(polyline_.col(next) - (r(next) * k / own) * direction.col(j));
    }
    // The index of the first control point after the corner
    vertex_ctrl[static_cast<std::size_t>(next)] = static_cast<Eigen::Index>(ctrl.size());
    if (next == m - 1 || r(next) <= 0)
    {
      for (int k = 0; k < p; ++k)
        ctrl.emplace_back(polyline_.col(next));
    }
  }

  const auto n = static_cast<Eigen::Index>(ctrl.size());
  control_points_.resize(polyline_.rows(), n);
  for (Eigen::Index i = 0; i < n; ++i)
    control_points_.col(i) = ctrl[static_cast<std::size_t>(i)];

  // Clamped knot vector, uniform inside, scaled to the polyline length. Uniform knots make every blend the same shape
  // at any radius and edge length; knots from the spacing of the control points would make small blends much sharper.
  knots_.resize(n + p + 1);
  knots_.head(p + 1).setZero();
  knots_.tail(p + 1).setConstant(length_);
  for (Eigen::Index j = 1; j < n - p; ++j)
    knots_(p + j) = length_ * static_cast<double>(j) / static_cast<double>(n - p);

  // Parameter standing for each input waypoint
  const auto greville = [&](Eigen::Index i) { return knots_.segment(i + 1, p).mean(); };
  Eigen::VectorXd distinct_parameter(m);
  for (Eigen::Index d = 0; d < m; ++d)
  {
    const Eigen::Index c = vertex_ctrl[static_cast<std::size_t>(d)];
    if (d == 0)
      distinct_parameter(d) = 0;
    else if (d == m - 1)
      distinct_parameter(d) = length_;
    else if (r(d) <= 0)
      distinct_parameter(d) = knots_(c + p);  // the curve equals the corner here
    else
      distinct_parameter(d) = (greville(c - 1) + greville(c)) / 2;  // the middle of the blend
  }

  radii_.resize(waypoints.cols());
  waypoint_parameters_.resize(waypoints.cols());
  for (Eigen::Index i = 0; i < waypoints.cols(); ++i)
  {
    const Eigen::Index d = distinct_of[static_cast<std::size_t>(i)];
    radii_(i) = r(d);
    waypoint_parameters_(i) = distinct_parameter(d);
  }
}

Eigen::VectorXd BlendedPath::position(double s) const { return derivative(s, 0); }

Eigen::VectorXd BlendedPath::derivative(double s, int order) const
{
  if (order < 0)
    throw std::invalid_argument("BlendedPath: derivative order must not be negative, got " + std::to_string(order));
  if (order > DEGREE)
    return Eigen::VectorXd::Zero(control_points_.rows());
  const double u = std::clamp(s, 0.0, length_);
  const Eigen::DenseIndex span = Basis::Span(u, DEGREE, knots_);
  const auto basis = Basis::BasisFunctionDerivatives(u, order, DEGREE, knots_);
  return control_points_.middleCols(span - DEGREE, DEGREE + 1) * basis.row(order).transpose().matrix();
}

double BlendedPath::length() const { return length_; }
const Eigen::VectorXd& BlendedPath::radii() const { return radii_; }
const Eigen::VectorXd& BlendedPath::waypointParameters() const { return waypoint_parameters_; }
const Eigen::MatrixXd& BlendedPath::controlPoints() const { return control_points_; }
const Eigen::Array<double, 1, Eigen::Dynamic>& BlendedPath::knots() const { return knots_; }
const Eigen::MatrixXd& BlendedPath::polyline() const { return polyline_; }

CornerBlendResult sampleBlendedPath(const BlendedPath& path, const CornerBlendOptions& options)
{
  if (!(options.max_step > 0))
    throw std::invalid_argument("sampleBlendedPath: max_step must be positive");

  // Arc length table over the knot spans and the waypoint parameters
  const auto& knots = path.knots();
  std::vector<double> u_table;
  for (Eigen::Index k = 0; k + 1 < knots.size(); ++k)
  {
    if (!(knots(k + 1) > knots(k)))
      continue;
    for (int i = 0; i < ARC_LENGTH_SUBDIVISIONS; ++i)
      u_table.push_back(knots(k) + (knots(k + 1) - knots(k)) * i / ARC_LENGTH_SUBDIVISIONS);
  }
  u_table.push_back(path.length());
  const Eigen::VectorXd& w = path.waypointParameters();
  u_table.insert(u_table.end(), w.data(), w.data() + w.size());
  std::sort(u_table.begin(), u_table.end());
  u_table.erase(std::unique(u_table.begin(), u_table.end()), u_table.end());

  std::vector<double> s_table(u_table.size(), 0.0);
  Eigen::VectorXd previous = path.position(u_table.front());
  for (std::size_t i = 1; i < u_table.size(); ++i)
  {
    Eigen::VectorXd current = path.position(u_table[i]);
    s_table[i] = s_table[i - 1] + (current - previous).norm();
    previous = std::move(current);
  }
  const auto arc_length = [&](double u) {
    const auto it = std::lower_bound(u_table.begin(), u_table.end(), u);
    return s_table[static_cast<std::size_t>(std::distance(u_table.begin(), it))];
  };
  const auto parameter = [&](double s) {
    const auto it = std::upper_bound(s_table.begin(), s_table.end(), s);
    if (it == s_table.begin())
      return u_table.front();
    if (it == s_table.end())
      return u_table.back();
    const auto i = static_cast<std::size_t>(std::distance(s_table.begin(), it));
    const double t = (s - s_table[i - 1]) / (s_table[i] - s_table[i - 1]);
    return u_table[i - 1] + t * (u_table[i] - u_table[i - 1]);
  };

  const long min_samples = std::max(options.min_samples, 2L);
  const double step = std::min(options.max_step, s_table.back() / static_cast<double>(min_samples - 1));

  // The waypoints of radius zero and the ends are reproduced exactly
  const Eigen::VectorXd& radii = path.radii();
  const auto exact_point = [&](Eigen::Index i) -> Eigen::VectorXd {
    if (w(i) <= 0)
      return path.polyline().col(0);
    if (w(i) >= path.length())
      return path.polyline().col(path.polyline().cols() - 1);
    if (radii(i) <= 0)
    {
      // The distinct waypoint this one was merged into: the polyline vertex nearest to the curve at its parameter
      const Eigen::VectorXd q = path.position(w(i));
      Eigen::Index best{ 0 };
      (path.polyline().colwise() - q).colwise().norm().minCoeff(&best);
      return path.polyline().col(best);
    }
    return path.position(w(i));
  };

  CornerBlendResult result;
  result.radii = radii;
  std::vector<Eigen::VectorXd> samples;
  samples.push_back(exact_point(0));
  result.waypoint_indices.push_back(0);
  double previous_u = 0;
  for (Eigen::Index i = 1; i < w.size(); ++i)
  {
    if (w(i) > w(i - 1))
    {
      // Equal steps in the arc length table, then bisection wherever the table underestimated a step
      const double s0 = arc_length(w(i - 1));
      const double s1 = arc_length(w(i));
      const auto pieces = std::max(1L, static_cast<long>(std::ceil((s1 - s0) / step)));
      std::vector<double> us;
      for (long k = 1; k < pieces; ++k)
        us.push_back(parameter(s0 + (s1 - s0) * static_cast<double>(k) / static_cast<double>(pieces)));
      us.push_back(w(i));
      std::vector<Eigen::VectorXd> points;
      for (std::size_t k = 0; k + 1 < us.size(); ++k)
        points.push_back(path.position(us[k]));
      points.push_back(exact_point(i));
      for (std::size_t k = 0; k < us.size();)
      {
        const Eigen::VectorXd& before = (k == 0) ? samples.back() : points[k - 1];
        const double u_before = (k == 0) ? previous_u : us[k - 1];
        if ((points[k] - before).norm() > options.max_step && us[k] - u_before > 1e-14 * path.length())
        {
          const double u_mid = (u_before + us[k]) / 2;
          us.insert(us.begin() + static_cast<std::ptrdiff_t>(k), u_mid);
          points.insert(points.begin() + static_cast<std::ptrdiff_t>(k), path.position(u_mid));
          continue;
        }
        ++k;
      }
      samples.insert(samples.end(), points.begin(), points.end());
      previous_u = w(i);
    }
    result.waypoint_indices.push_back(static_cast<Eigen::Index>(samples.size()) - 1);
  }

  result.states.resize(path.polyline().rows(), static_cast<Eigen::Index>(samples.size()));
  for (std::size_t i = 0; i < samples.size(); ++i)
    result.states.col(static_cast<Eigen::Index>(i)) = samples[i];
  return result;
}

CornerBlendResult blendCorners(const Eigen::Ref<const Eigen::MatrixXd>& waypoints,
                               const Eigen::Ref<const Eigen::VectorXd>& radii,
                               const CornerBlendOptions& options)
{
  if (waypoints.cols() < 1)
    throw std::invalid_argument("blendCorners: need at least one waypoint");
  if (waypoints.cols() != radii.size())
    throw std::invalid_argument("blendCorners: " + std::to_string(waypoints.cols()) + " waypoints but " +
                                std::to_string(radii.size()) + " radii");

  // A path that does not move is its single point
  if ((waypoints.colwise() - waypoints.col(0)).colwise().norm().maxCoeff() <= DUPLICATE_TOLERANCE)
  {
    CornerBlendResult result;
    result.states = waypoints.col(0);
    result.waypoint_indices.assign(static_cast<std::size_t>(waypoints.cols()), 0);
    result.radii = Eigen::VectorXd::Zero(waypoints.cols());
    return result;
  }

  return sampleBlendedPath(BlendedPath(waypoints, radii, options.min_corner_spacing), options);
}

tesseract::command_language::CompositeInstruction
blendCorners(const tesseract::command_language::CompositeInstruction& program,
             const Eigen::Ref<const Eigen::VectorXd>& radii,
             const CornerBlendOptions& options)
{
  using tesseract::command_language::CompositeInstruction;
  using tesseract::command_language::InstructionPoly;
  using tesseract::command_language::JointWaypointPoly;
  using tesseract::command_language::MoveInstructionPoly;

  const auto moves = program.flatten(tesseract::command_language::moveFilter);
  if (moves.empty())
    return program;
  if (static_cast<Eigen::Index>(moves.size()) != radii.size())
    throw std::invalid_argument("blendCorners: " + std::to_string(moves.size()) + " move instructions but " +
                                std::to_string(radii.size()) + " radii");

  const auto& first = moves.front().get().as<MoveInstructionPoly>().getWaypoint();
  if (!first.isJointWaypoint() && !first.isStateWaypoint())
    throw std::invalid_argument("blendCorners: every move instruction must hold a joint or state waypoint");
  const auto joint_ids = tesseract::command_language::getJointIds(first);

  Eigen::MatrixXd waypoints(static_cast<Eigen::Index>(joint_ids.size()), static_cast<Eigen::Index>(moves.size()));
  for (std::size_t i = 0; i < moves.size(); ++i)
  {
    const auto& wp = moves[i].get().as<MoveInstructionPoly>().getWaypoint();
    if (!wp.isJointWaypoint() && !wp.isStateWaypoint())
      throw std::invalid_argument("blendCorners: every move instruction must hold a joint or state waypoint");
    if (tesseract::command_language::getJointIds(wp) != joint_ids)
      throw std::invalid_argument("blendCorners: every waypoint must have the joint ids of the first one");
    waypoints.col(static_cast<Eigen::Index>(i)) = tesseract::command_language::getJointPosition(wp);
  }

  const CornerBlendResult blended = blendCorners(waypoints, radii, options);

  // Replace each move instruction by the samples of the edge that ends at it, keeping the nesting of the program
  std::size_t move_index{ 0 };
  const std::function<CompositeInstruction(const CompositeInstruction&)> rebuild =
      [&](const CompositeInstruction& composite) {
        CompositeInstruction out{ composite };
        out.clear();
        for (const InstructionPoly& instruction : composite)
        {
          if (instruction.isCompositeInstruction())
          {
            out.push_back(rebuild(instruction.as<CompositeInstruction>()));
            continue;
          }
          if (!instruction.isMoveInstruction())
          {
            out.push_back(instruction);
            continue;
          }

          const auto& move = instruction.as<MoveInstructionPoly>();
          const Eigen::Index end = blended.waypoint_indices[move_index];
          const Eigen::Index begin = (move_index == 0) ? end : blended.waypoint_indices[move_index - 1] + 1;
          ++move_index;
          for (Eigen::Index k = begin; k < end; ++k)
          {
            MoveInstructionPoly child = move.createChild();
            tesseract::command_language::setJointPosition(child.getWaypoint(), blended.states.col(k));
            if (child.getWaypoint().isJointWaypoint())
              child.getWaypoint().as<JointWaypointPoly>().setIsConstrained(false);
            if (!move.getPathProfile().empty())
            {
              child.setProfile(move.getPathProfile());
              child.setPathProfile(move.getPathProfile());
            }
            out.push_back(child);
          }
          // A move whose waypoint was merged with the previous one keeps it, so no instruction is lost
          MoveInstructionPoly corner{ move };
          tesseract::command_language::setJointPosition(corner.getWaypoint(), blended.states.col(end));
          out.push_back(corner);
        }
        return out;
      };
  return rebuild(program);
}

}  // namespace tesseract::motion_planners
