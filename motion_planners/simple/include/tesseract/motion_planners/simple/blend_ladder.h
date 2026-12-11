/**
 * @file blend_ladder.h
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
#ifndef TESSERACT_MOTION_PLANNERS_SIMPLE_BLEND_LADDER_H
#define TESSERACT_MOTION_PLANNERS_SIMPLE_BLEND_LADDER_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
#include <cstddef>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/command_language/fwd.h>

namespace tesseract::motion_planners
{
/**
 * @brief The rungs of the ladder, each more conservative than the one before
 * @details A planner returns a polyline that is collision-free at its margin. Blending its corners leaves that
 * geometry, so the blended trajectory is validated again. Where it fails, the ladder steps down until it passes:
 *
 * | Rung | Action | Still blended? |
 * |---|---|---|
 * | 0 | as planned | yes |
 * | 1 | shrink blending at the waypoints of the offending edges | elsewhere yes |
 * | 2 | minimum blending at those waypoints | elsewhere yes |
 * | 3 | minimum blending everywhere, one continuous motion | no |
 * | 4 | on the offending edges, rest-to-rest motion with a stop at each of their waypoints | elsewhere yes |
 * | 5 | every edge rest-to-rest | no |
 *
 * Rung 5 tracks each edge of the polyline exactly and stops at every waypoint, so if the polyline is collision-free
 * at the planning margin and validation uses a margin no larger, rung 5 passes.
 */
enum class BlendRung : int
{
  AS_PLANNED = 0,
  LOCAL_REDUCE = 1,
  LOCAL_MINIMUM = 2,
  GLOBAL_MINIMUM = 3,
  PER_EDGE_LOCAL = 4,
  PER_EDGE_GLOBAL = 5
};

/** @brief The name of a rung, e.g. "local reduce" */
std::string toString(BlendRung rung);

/** @brief How the rungs change the blend radii */
struct BlendLadderOptions
{
  /** @brief Rung 1 multiplies the radii at the waypoints of the offending edges by this factor, in (0, 1) */
  double reduction_factor{ 0.5 };

  /**
   * @brief The radius of minimum blending, used by rungs 2 and 3 (joint-space distance)
   * @details Positive, so the path stays one continuous motion without stops; a radius of zero is a stop.
   */
  double minimum_radius{ 1e-5 };
};

/** @brief The state of the ladder, carried from rung to rung */
struct BlendLadderState
{
  /** @brief The rung the current trajectory was generated at */
  BlendRung rung{ BlendRung::AS_PLANNED };

  /** @brief The blend radius per waypoint as planned, after clamping to half of each adjacent edge */
  Eigen::VectorXd planned_radii;

  /** @brief The blend radius per waypoint after the local rungs 1 and 2, used where rung 4 still blends */
  Eigen::VectorXd local_radii;

  /**
   * @brief Per edge of the polyline, edge i joining waypoints i and i + 1: whether a validation found an invalid
   * sample on it. Accumulates over the rungs.
   */
  std::vector<bool> offending_edges;

  bool operator==(const BlendLadderState& rhs) const;
  bool operator!=(const BlendLadderState& rhs) const;
};

/** @brief What a rung generates */
struct BlendRungPlan
{
  /** @brief The blend radius per waypoint */
  Eigen::VectorXd radii;

  /** @brief Per waypoint, whether the motion comes to rest there; the ends of the path are always at rest */
  std::vector<bool> rest;
};

/**
 * @brief The joint positions of the move instructions of a program, one column each, in the order of flatten
 * @throws std::invalid_argument if a move instruction does not hold a joint or state waypoint, or the joint ids differ
 */
Eigen::MatrixXd getJointPolyline(const tesseract::command_language::CompositeInstruction& program);

/**
 * @brief The ladder state at rung 0
 * @param polyline The waypoints, one column each
 * @param radii The blend radius per waypoint as requested; clamped as the blending clamps it
 */
BlendLadderState initBlendLadder(const Eigen::Ref<const Eigen::MatrixXd>& polyline,
                                 const Eigen::Ref<const Eigen::VectorXd>& radii);

/**
 * @brief For each move instruction of a program, the index of the move instruction of its blended program that stands
 * for it
 * @details blendCorners keeps the identity of each move instruction and gives the samples in between new ones, so the
 * move instructions of the polyline are found in order in the blended program.
 * @param program The program that was blended
 * @param blended The result of blendCorners(program, ...)
 * @throws std::invalid_argument if a move instruction of the program is not found in order
 */
std::vector<std::size_t> getBlendedWaypointIndices(const tesseract::command_language::CompositeInstruction& program,
                                                   const tesseract::command_language::CompositeInstruction& blended);

/**
 * @brief Marks the edges that hold invalid steps of a validation of the blended program
 * @details Step k is taken as the motion from sample k to sample k + 1, which covers the step index of the discrete,
 * the longest valid segment and the continuous contact checks. A sample between two waypoints lies on their edge; the
 * sample of a waypoint lies on both edges that meet there.
 * @param state The ladder state whose offending edges are extended
 * @param waypoint_indices The sample index of each waypoint, see getBlendedWaypointIndices
 * @param invalid_steps The invalid step indices
 */
void markOffendingEdges(BlendLadderState& state,
                        const std::vector<std::size_t>& waypoint_indices,
                        const std::vector<std::size_t>& invalid_steps);

/**
 * @brief Steps the ladder down to a rung and returns what it generates
 * @details The rungs act on the waypoints of the offending edges. When no edge is known to be offending, which is the
 * case when only the time parameterization failed so far, every edge counts as offending.
 * @param state The ladder state; its rung and local radii are updated
 * @param rung The rung to step to; AS_PLANNED returns the planned radii
 * @param options How the rungs change the radii
 * @throws std::invalid_argument for options out of range
 */
BlendRungPlan stepBlendLadder(BlendLadderState& state, BlendRung rung, const BlendLadderOptions& options);

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_SIMPLE_BLEND_LADDER_H
