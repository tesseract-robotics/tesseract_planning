/**
 * @file blend_ladder.cpp
 * @brief The fallback ladder of a blended trajectory that fails validation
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
#include <stdexcept>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/simple/blend_ladder.h>
#include <tesseract/motion_planners/simple/corner_blending.h>

#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/waypoint_poly.h>
#include <tesseract/command_language/utils.h>

namespace tesseract::motion_planners
{
std::string toString(BlendRung rung)
{
  switch (rung)
  {
    case BlendRung::AS_PLANNED:
      return "as planned";
    case BlendRung::LOCAL_REDUCE:
      return "local reduce";
    case BlendRung::LOCAL_MINIMUM:
      return "local minimum";
    case BlendRung::GLOBAL_MINIMUM:
      return "global minimum";
    case BlendRung::PER_EDGE_LOCAL:
      return "per-edge local";
    case BlendRung::PER_EDGE_GLOBAL:
      return "per-edge global";
  }
  return "unknown";  // LCOV_EXCL_LINE
}

bool BlendLadderState::operator==(const BlendLadderState& rhs) const
{
  return rung == rhs.rung && planned_radii.size() == rhs.planned_radii.size() && planned_radii == rhs.planned_radii &&
         local_radii.size() == rhs.local_radii.size() && local_radii == rhs.local_radii &&
         offending_edges == rhs.offending_edges;
}

bool BlendLadderState::operator!=(const BlendLadderState& rhs) const { return !operator==(rhs); }

Eigen::MatrixXd getJointPolyline(const tesseract::command_language::CompositeInstruction& program)
{
  using tesseract::command_language::MoveInstructionPoly;

  const auto moves = program.flatten(tesseract::command_language::moveFilter);
  if (moves.empty())
    return {};

  const auto& first = moves.front().get().as<MoveInstructionPoly>().getWaypoint();
  if (!first.isJointWaypoint() && !first.isStateWaypoint())
    throw std::invalid_argument("getJointPolyline: every move instruction must hold a joint or state waypoint");
  const auto joint_ids = tesseract::command_language::getJointIds(first);

  Eigen::MatrixXd polyline(static_cast<Eigen::Index>(joint_ids.size()), static_cast<Eigen::Index>(moves.size()));
  for (std::size_t i = 0; i < moves.size(); ++i)
  {
    const auto& wp = moves[i].get().as<MoveInstructionPoly>().getWaypoint();
    if (!wp.isJointWaypoint() && !wp.isStateWaypoint())
      throw std::invalid_argument("getJointPolyline: every move instruction must hold a joint or state waypoint");
    if (tesseract::command_language::getJointIds(wp) != joint_ids)
      throw std::invalid_argument("getJointPolyline: every waypoint must have the joint ids of the first one");
    polyline.col(static_cast<Eigen::Index>(i)) = tesseract::command_language::getJointPosition(wp);
  }
  return polyline;
}

BlendLadderState initBlendLadder(const Eigen::Ref<const Eigen::MatrixXd>& polyline,
                                 const Eigen::Ref<const Eigen::VectorXd>& radii)
{
  if (polyline.cols() != radii.size())
    throw std::invalid_argument("initBlendLadder: " + std::to_string(polyline.cols()) + " waypoints but " +
                                std::to_string(radii.size()) + " radii");

  BlendLadderState state;
  // The radii as the blending clamps them, so the rungs shrink what is actually blended
  state.planned_radii = blendCorners(polyline, radii, CornerBlendOptions{}).radii;
  state.local_radii = state.planned_radii;
  state.offending_edges.assign(static_cast<std::size_t>(std::max<Eigen::Index>(polyline.cols() - 1, 0)), false);
  return state;
}

std::vector<std::size_t> getBlendedWaypointIndices(const tesseract::command_language::CompositeInstruction& program,
                                                   const tesseract::command_language::CompositeInstruction& blended)
{
  using tesseract::command_language::MoveInstructionPoly;

  const auto moves = program.flatten(tesseract::command_language::moveFilter);
  const auto samples = blended.flatten(tesseract::command_language::moveFilter);

  std::vector<std::size_t> indices;
  indices.reserve(moves.size());
  std::size_t k{ 0 };
  for (const auto& move : moves)
  {
    const auto& uuid = move.get().as<MoveInstructionPoly>().getUUID();
    while (k < samples.size() && samples[k].get().as<MoveInstructionPoly>().getUUID() != uuid)
      ++k;
    if (k == samples.size())
      throw std::invalid_argument("getBlendedWaypointIndices: move instruction " + std::to_string(indices.size()) +
                                  " of the program is not found in order in the blended program");
    indices.push_back(k++);
  }
  return indices;
}

void markOffendingEdges(BlendLadderState& state,
                        const std::vector<std::size_t>& waypoint_indices,
                        const std::vector<std::size_t>& invalid_steps)
{
  if (waypoint_indices.size() < 2)
    return;
  if (state.offending_edges.size() != waypoint_indices.size() - 1)
    throw std::invalid_argument("markOffendingEdges: the ladder state has " +
                                std::to_string(state.offending_edges.size()) + " edges but there are " +
                                std::to_string(waypoint_indices.size()) + " waypoints");

  const std::size_t last = waypoint_indices.back();
  const auto mark_sample = [&](std::size_t sample) {
    // The first waypoint whose sample is not before this one
    const auto it = std::lower_bound(waypoint_indices.begin(), waypoint_indices.end(), sample);
    const auto j = static_cast<std::size_t>(std::distance(waypoint_indices.begin(), it));
    if (it != waypoint_indices.end() && *it == sample)
    {
      // The sample of waypoint j lies on both edges that meet there
      if (j > 0)
        state.offending_edges[j - 1] = true;
      if (j < state.offending_edges.size())
        state.offending_edges[j] = true;
      return;
    }
    if (j > 0 && j <= state.offending_edges.size())
      state.offending_edges[j - 1] = true;
  };

  for (const std::size_t step : invalid_steps)
  {
    mark_sample(std::min(step, last));
    mark_sample(std::min(step + 1, last));
  }
}

BlendRungPlan stepBlendLadder(BlendLadderState& state, BlendRung rung, const BlendLadderOptions& options)
{
  // Negated so that NaN is rejected too
  if (!(options.reduction_factor > 0.0 && options.reduction_factor < 1.0))  // NOLINT(readability-simplify-boolean-expr)
    throw std::invalid_argument("stepBlendLadder: the reduction factor must be in (0, 1)");
  if (!(options.minimum_radius > 0.0))
    throw std::invalid_argument("stepBlendLadder: the minimum radius must be positive");

  const Eigen::Index n = state.planned_radii.size();
  if (state.local_radii.size() != n ||
      static_cast<Eigen::Index>(state.offending_edges.size()) != std::max<Eigen::Index>(n - 1, 0))
    throw std::invalid_argument("stepBlendLadder: inconsistent ladder state");

  // The waypoints of the offending edges; every waypoint when none is known
  const bool any_offending =
      std::any_of(state.offending_edges.begin(), state.offending_edges.end(), [](bool b) { return b; });
  std::vector<bool> offending_waypoints(static_cast<std::size_t>(n), !any_offending);
  for (std::size_t e = 0; e < state.offending_edges.size(); ++e)
  {
    if (state.offending_edges[e])
    {
      offending_waypoints[e] = true;
      offending_waypoints[e + 1] = true;
    }
  }

  BlendRungPlan plan;
  plan.rest.assign(static_cast<std::size_t>(n), false);
  if (n > 0)
  {
    plan.rest.front() = true;
    plan.rest.back() = true;
  }

  // A positive radius stays positive, so the minimum still blends; a radius of zero, a stop as planned, stays zero
  const auto minimum = [&](double radius) { return (radius > 0.0) ? std::min(radius, options.minimum_radius) : 0.0; };

  switch (rung)
  {
    case BlendRung::AS_PLANNED:
      plan.radii = state.planned_radii;
      break;
    case BlendRung::LOCAL_REDUCE:
      for (Eigen::Index i = 0; i < n; ++i)
        if (offending_waypoints[static_cast<std::size_t>(i)] && state.local_radii(i) > 0.0)
          state.local_radii(i) =
              std::max(state.local_radii(i) * options.reduction_factor, minimum(state.local_radii(i)));
      plan.radii = state.local_radii;
      break;
    case BlendRung::LOCAL_MINIMUM:
      for (Eigen::Index i = 0; i < n; ++i)
        if (offending_waypoints[static_cast<std::size_t>(i)])
          state.local_radii(i) = minimum(state.local_radii(i));
      plan.radii = state.local_radii;
      break;
    case BlendRung::GLOBAL_MINIMUM:
      plan.radii = state.planned_radii.unaryExpr(minimum);
      break;
    case BlendRung::PER_EDGE_LOCAL:
      plan.radii = state.local_radii;
      for (Eigen::Index i = 0; i < n; ++i)
      {
        if (offending_waypoints[static_cast<std::size_t>(i)])
        {
          plan.radii(i) = 0;
          plan.rest[static_cast<std::size_t>(i)] = true;
        }
      }
      break;
    case BlendRung::PER_EDGE_GLOBAL:
      plan.radii = Eigen::VectorXd::Zero(n);
      plan.rest.assign(static_cast<std::size_t>(n), true);
      break;
  }

  state.rung = rung;
  return plan;
}

}  // namespace tesseract::motion_planners
