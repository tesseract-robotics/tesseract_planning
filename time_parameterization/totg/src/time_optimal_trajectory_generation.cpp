/*
 * Copyright (c) 2011, Georgia Tech Research Corporation
 * All rights reserved.
 *
 * Author: Tobias Kunz <tobias@gatech.edu>
 * Date: 05/2012
 *
 * Humanoid Robotics Lab      Georgia Institute of Technology
 * Director: Mike Stilman     http://www.golems.org
 *
 * Algorithm details and publications:
 * http://www.golems.org/node/1570
 *
 * This file is provided under the following "BSD-style" License:
 *   Redistribution and use in source and binary forms, with or
 *   without modification, are permitted provided that the following
 *   conditions are met:
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
 *   CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 *   INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 *   MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *   DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 *   CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *   SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *   LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF
 *   USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 *   AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *   LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *   ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *   POSSIBILITY OF SUCH DAMAGE.
 */

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <iterator>
#include <optional>
#include <limits>
#include <stdexcept>
#include <string>
#include <Eigen/Geometry>
#include <algorithm>
#include <functional>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <cmath>
#include <vector>
#include <tesseract/common/logging.h>
#include <cassert>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/totg/time_optimal_trajectory_generation.h>
#include <tesseract/time_parameterization/totg/time_optimal_trajectory_generation_profiles.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/poly/instruction_poly.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/common/kinematic_limits.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/utils.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/environment/environment.h>

constexpr double EPS = 0.000001;

// Switching points within this many ulps of each other, the ulp taken at the larger of the two, are one point. The
// computed positions of one point, as of the zero tangent of a joint that reverses at a split blend's middle and of the
// limit step there, differ by the rounding of the few operations that compute them, a few ulps, and slopes read at a
// third of a gap that small cannot rise above rounding. Any wider gap is taken as resolved, and its points stay
// distinct
constexpr double SWITCHING_POINT_COINCIDENCE_ULPS = 16.0;

/** @brief Whether s and point are one switching point: within SWITCHING_POINT_COINCIDENCE_ULPS ulps of each other */
static bool coincide(double s, double point)
{
  const double larger = std::max(std::abs(s), std::abs(point));
  const double ulp = std::nextafter(larger, std::numeric_limits<double>::infinity()) - larger;
  return std::abs(s - point) <= SWITCHING_POINT_COINCIDENCE_ULPS * ulp;
}

// Waypoint directions whose dot product is at most this turn back, as MoveIt2 tests them
constexpr double REVERSAL_COS = -1.0 + 1e-5;

/** @brief Whether the path through before, corner and after turns back at corner, as compute and Path both test it */
static bool turnsBack(const Eigen::VectorXd& before, const Eigen::VectorXd& corner, const Eigen::VectorXd& after)
{
  return (corner - before).normalized().dot((after - corner).normalized()) <= REVERSAL_COS;
}

// Corner blends of a smaller radius approach the integration's resolution; the path velocity there is about
// sqrt(amax * radius) anyway, so stopping costs little
constexpr double MIN_BLEND_RADIUS = 1e-4;

namespace tesseract::time_parameterization
{
namespace
{
/** @brief The largest double below value */
inline double justBelow(double value) { return std::nextafter(value, -std::numeric_limits<double>::infinity()); }

/** @brief The circular arc that blends a corner: it leaves the corner distance back along start_direction */
struct CornerBlend
{
  Eigen::VectorXd start_direction;
  Eigen::VectorXd end_direction;
  double angle{ 0 };
  double distance{ 0 };
  double radius{ 0 };
};

/**
 * @brief The blend from the line through start and intersection onto the line through intersection and end, deviating
 * at most max_deviation from intersection; nothing where either side is shorter than 1e-6 or the path goes straight on
 */
std::optional<CornerBlend> cornerBlend(const Eigen::VectorXd& start,
                                       const Eigen::VectorXd& intersection,
                                       const Eigen::VectorXd& end,
                                       double max_deviation)
{
  if ((intersection - start).norm() < 0.000001 || (end - intersection).norm() < 0.000001)
    return std::nullopt;

  CornerBlend blend;
  blend.start_direction = (intersection - start).normalized();
  blend.end_direction = (end - intersection).normalized();
  if ((blend.start_direction - blend.end_direction).norm() < 0.000001)
    return std::nullopt;

  // The directions differ, so the angle is not zero; clamping keeps acos from a NaN where rounding takes the dot
  // product below -1 (https://github.com/ros-planning/moveit/pull/1861)
  blend.angle = acos(std::max(-1.0, blend.start_direction.dot(blend.end_direction)));

  // The paper multiplies start_distance and end_distance by 0.5 but the original implementation does not
  const double start_distance = (start - intersection).norm();
  const double end_distance = (end - intersection).norm();
  const double deviation_distance = max_deviation * sin(0.5 * blend.angle) / (1.0 - cos(0.5 * blend.angle));
  blend.distance = std::min({ start_distance, end_distance, deviation_distance });
  blend.radius = blend.distance / tan(0.5 * blend.angle);
  return blend;
}

/**
 * @brief Whether, where the factors step from before to after, the acceleration is taken from before the step: where
 * the acceleration has a value on each side, the side with the lower acceleration factor holds the one within the
 * limits of both, as both sides scale the same limits; at equal factors the side after the step is taken
 */
bool accelerationFromBefore(const totg::LimitScale& before, const totg::LimitScale& after)
{
  return before.acceleration < after.acceleration;
}

/**
 * @brief Whether the corner at waypoint corner turns back, or blends at a radius the integration cannot resolve, as
 * Path would blend it within max_deviation
 */
bool stopsAtCorner(const Eigen::VectorXd& before,
                   const Eigen::VectorXd& corner,
                   const Eigen::VectorXd& after,
                   double max_deviation)
{
  if (turnsBack(before, corner, after))
    return true;

  const std::optional<CornerBlend> blend =
      cornerBlend(0.5 * (before + corner), corner, 0.5 * (corner + after), max_deviation);
  return blend && blend->radius < MIN_BLEND_RADIUS;
}

/**
 * @brief The largest velocity along direction at which every joint keeps within max_velocity, and the first joint
 * that sets it; -1 where no joint moves along direction. Each joint's limit is max_velocity[i] * scale.
 */
std::pair<double, Eigen::Index> velocityLimitAlong(const Eigen::VectorXd& direction,
                                                   const Eigen::VectorXd& max_velocity,
                                                   double scale = 1.0)
{
  std::pair<double, Eigen::Index> limit{ std::numeric_limits<double>::max(), -1 };
  for (Eigen::Index i = 0; i < max_velocity.size(); ++i)
  {
    const double joint_limit = (max_velocity[i] * scale) / std::abs(direction[i]);
    if (joint_limit < limit.first)
      limit = { joint_limit, i };
  }
  return limit;
}

/** @brief Throw, naming the factor's kind, unless factor is in (0, 1] */
void checkScalingFactor(double factor, const std::string& kind)
{
  // Written as a negation so a NaN factor throws too
  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (!((factor > 0.0) && (factor <= 1.0)))
    throw std::runtime_error("TimeOptimalTrajectoryGeneration, " + kind + " scale factor must be in (0, 1]!");
}

/** @brief The componentwise minimum of two limit scales */
totg::LimitScale min(const totg::LimitScale& a, const totg::LimitScale& b)
{
  return { std::min(a.velocity, b.velocity), std::min(a.acceleration, b.acceleration) };
}

/**
 * @brief Write states[j] to waypoint kept[j], moving it where the state has a position; of a state with more joints
 * than the waypoints, only their joints
 */
void writePointStates(InstructionsTrajectory& trajectory,
                      const std::vector<std::size_t>& kept,
                      const std::vector<totg::Trajectory::PointState>& states)
{
  const Eigen::Index dof = trajectory.dof();
  for (std::size_t j = 0; j < kept.size(); ++j)
  {
    const totg::Trajectory::PointState& state = states[j];
    const auto i = static_cast<Eigen::Index>(kept[j]);
    trajectory.setData(i, state.velocity.head(dof), state.acceleration.head(dof), state.time);
    if (state.position)
      trajectory.getPosition(i) = state.position->head(dof);
  }
}

/**
 * @brief The path velocity a boundary waypoint's velocity gives the path's first (at_start) or last segment: 0 for an
 * empty or zero velocity, nothing (logged) for one that is malformed, exceeds the velocity limits, is not zero where
 * the path has a single point, or does not point forward along that segment. Capped where turning the velocity onto the
 * segment takes a joint over its limit
 */
std::optional<double> boundaryPathVelocity(const Eigen::VectorXd& velocity,
                                           const std::vector<Eigen::VectorXd>& points,
                                           const Eigen::VectorXd& max_velocity,
                                           bool at_start)
{
  const char* boundary = at_start ? "start" : "end";
  if (velocity.size() == 0)
    return 0.0;
  if (velocity.size() != max_velocity.size() || !velocity.allFinite())
  {
    TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, the {} velocity must be finite, with one value per joint.",
                        boundary);
    return std::nullopt;
  }
  if (((velocity.cwiseAbs() - max_velocity).array() > 1e-12 * max_velocity.array()).any())
  {
    TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, the {} velocity exceeds the velocity limits.", boundary);
    return std::nullopt;
  }
  if (velocity.norm() <= 1e-9)
    return 0.0;
  if (points.size() == 1)
  {
    TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, the program does not move, so it cannot {} in motion.",
                        boundary);
    return std::nullopt;
  }

  const Eigen::VectorXd direction =
      at_start ? (points[1] - points[0]).normalized() : (points.back() - points[points.size() - 2]).normalized();
  const double along = velocity.dot(direction);
  const double sideways = (velocity - along * direction).norm();
  if (!(along > 0.0) || sideways > 1e-9 + (1e-3 * along))
  {
    TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, the {} velocity must point forward along the path.",
                        boundary);
    return std::nullopt;
  }
  // Turned onto the path, the velocity can exceed a joint's limit by about the angle it is turned by
  return std::min(along, velocityLimitAlong(direction, max_velocity).first);
}

/** @brief Whether any non-move instruction lies between the moves moves[first] and moves[second] */
bool hasInstructionsBetween(
    const tesseract::command_language::CompositeInstruction& composite,
    const std::vector<std::reference_wrapper<tesseract::command_language::InstructionPoly>>& moves,
    std::size_t first,
    std::size_t second)
{
  const auto instructions = composite.flatten();
  std::size_t move = 0;
  std::size_t first_index{ 0 };
  for (std::size_t i = 0; i < instructions.size() && move <= second; ++i)
  {
    if (&instructions[i].get() != &moves[move].get())
      continue;
    if (move == first)
      first_index = i;
    if (move == second)
      return (i - first_index) != (second - first);
    ++move;
  }
  return false;
}

/** @brief Instructions to insert before an instruction, by the address of that instruction */
using Insertions = std::unordered_map<const tesseract::command_language::InstructionPoly*,
                                      std::vector<tesseract::command_language::InstructionPoly>>;

/** @brief Remove the dropped instructions from the composite, at any depth, and insert the inserted ones */
void rebuildComposite(tesseract::command_language::CompositeInstruction& composite,
                      const std::unordered_set<const tesseract::command_language::InstructionPoly*>& dropped,
                      Insertions& inserted)
{
  // Each element is tested at its own address before the vector holding it is replaced
  std::vector<tesseract::command_language::InstructionPoly> remaining;
  remaining.reserve(composite.size());
  for (auto& instruction : composite)
  {
    if (instruction.isCompositeInstruction())
      rebuildComposite(instruction.as<tesseract::command_language::CompositeInstruction>(), dropped, inserted);
    if (dropped.count(&instruction) != 0)
      continue;
    auto before = inserted.find(&instruction);
    if (before != inserted.end())
      std::move(before->second.begin(), before->second.end(), std::back_inserter(remaining));
    remaining.push_back(std::move(instruction));
  }
  composite.setInstructions(std::move(remaining));
}

/**
 * @brief Remove from the composite, at any depth, every move in moves that is not listed in kept, and insert the
 * inserted instructions
 */
void rebuildProgram(tesseract::command_language::CompositeInstruction& composite,
                    const std::vector<std::reference_wrapper<tesseract::command_language::InstructionPoly>>& moves,
                    const std::vector<std::size_t>& kept,
                    Insertions inserted = {})
{
  if (kept.size() == moves.size() && inserted.empty())
    return;

  std::unordered_set<const tesseract::command_language::InstructionPoly*> dropped;
  if (kept.size() != moves.size())
  {
    for (const auto& move : moves)
      dropped.insert(&move.get());
    for (std::size_t index : kept)
      dropped.erase(&moves[index].get());
  }

  rebuildComposite(composite, dropped, inserted);
}
}  // namespace

TimeOptimalTrajectoryGeneration::TimeOptimalTrajectoryGeneration(std::string name)
  : TimeParameterization(std::move(name))
{
}

bool TimeOptimalTrajectoryGeneration::compute(tesseract::command_language::CompositeInstruction& composite_instruction,
                                              const tesseract::environment::Environment& env,
                                              const tesseract::common::ProfileDictionary& profiles) const
{
  auto flattened = composite_instruction.flatten(tesseract::command_language::moveFilter);
  if (flattened.empty())
    return true;

  const tesseract::common::ManipulatorInfo manip_info = composite_instruction.getManipulatorInfo();
  auto jg = env.getJointGroup(manip_info.manipulator);
  tesseract::common::KinematicLimits limits = jg->getLimits();
  Eigen::MatrixX2d velocity_limits{ limits.velocity_limits };
  Eigen::MatrixX2d acceleration_limits{ limits.acceleration_limits };

  auto ci_profile = profiles.getProfile<TimeOptimalTrajectoryGenerationCompositeProfile>(
      name_,
      composite_instruction.getProfile(name_),
      std::make_shared<TimeOptimalTrajectoryGenerationCompositeProfile>());
  if (!ci_profile)
    throw std::runtime_error("TimeOptimalTrajectoryGeneration: Invalid composite profile");

  if (ci_profile->override_limits)
  {
    velocity_limits = ci_profile->velocity_limits;
    acceleration_limits = ci_profile->acceleration_limits;
  }

  // Set scaling factors
  checkScalingFactor(ci_profile->max_velocity_scaling_factor, "velocity");
  checkScalingFactor(ci_profile->max_acceleration_scaling_factor, "acceleration");

  // Without a positive tolerance the core leaves corners unblended, which no finite acceleration can follow
  if (!(ci_profile->path_tolerance > 0.0))
    throw std::runtime_error("TimeOptimalTrajectoryGeneration, path tolerance must be greater than zero!");

  // With NaN or infinity every waypoint would repeat the start; below 1e-5 dedup keeps segments too short for the
  // corner blends
  if (!std::isfinite(ci_profile->min_angle_change) || ci_profile->min_angle_change < 1e-5)
    throw std::runtime_error("TimeOptimalTrajectoryGeneration, min angle change must be finite and at least 1e-5!");

  if (!std::isfinite(ci_profile->upsample_dt) || ci_profile->upsample_dt < 0.0)
    throw std::runtime_error("TimeOptimalTrajectoryGeneration, upsample dt must be finite and not negative!");

  if (ci_profile->upsample_num_waypoints < 0)
    throw std::runtime_error("TimeOptimalTrajectoryGeneration, upsample number of waypoints must not be negative!");

  if (ci_profile->upsample_dt > 0.0 && ci_profile->upsample_num_waypoints > 0)
    throw std::runtime_error("TimeOptimalTrajectoryGeneration, set upsample dt or upsample number of waypoints, not "
                             "both!");

  // The core takes one symmetric limit per joint, so each joint gets the tighter of its two sides
  const Eigen::Index num_joints = jg->numJoints();
  const auto tighter_side = [num_joints](const Eigen::MatrixX2d& limits, const std::string& kind) {
    const std::string error = "TimeOptimalTrajectoryGeneration, " + kind + " limits must ";
    if (limits.rows() != num_joints)
      throw std::runtime_error(error + "have one row per joint!");

    // Written as a negation so a NaN limit fails too
    if (!((limits.col(0).array() <= 0.0).all() && (limits.col(1).array() >= 0.0).all()))
      throw std::runtime_error(error + "have lower <= 0 <= upper!");

    // The core compares curves derived from the limits, which an infinite limit leaves to rounding and NaN
    if (!limits.allFinite())
      throw std::runtime_error(error + "be finite!");

    return Eigen::VectorXd((-limits.col(0)).cwiseMin(limits.col(1)));
  };
  const Eigen::VectorXd max_velocity = tighter_side(velocity_limits, "velocity");
  const Eigen::VectorXd max_acceleration = tighter_side(acceleration_limits, "acceleration");

  // Entry i scales the limits along the motion into waypoint i: the factors of the move's profile where it has one,
  // and the composite profile's otherwise
  std::vector<totg::LimitScale> move_scales(
      flattened.size(), { ci_profile->max_velocity_scaling_factor, ci_profile->max_acceleration_scaling_factor });
  for (std::size_t i = 0; i < flattened.size(); ++i)
  {
    const auto& mi = flattened[i].get().as<tesseract::command_language::MoveInstructionPoly>();
    const auto move_profile =
        profiles.getProfile<TimeOptimalTrajectoryGenerationMoveProfile>(name_, mi.getProfile(name_));
    if (!move_profile)
      continue;

    checkScalingFactor(move_profile->max_velocity_scaling_factor, "move profile velocity");
    checkScalingFactor(move_profile->max_acceleration_scaling_factor, "move profile acceleration");
    move_scales[i] = { move_profile->max_velocity_scaling_factor, move_profile->max_acceleration_scaling_factor };
  }

  // The limits and the loops below index every waypoint by the group's joints
  const std::vector<tesseract::common::JointId>& group_joint_ids = jg->getJointIds();
  const Eigen::VectorXd& first_position = flattened.front()
                                              .get()
                                              .as<tesseract::command_language::MoveInstructionPoly>()
                                              .getWaypoint()
                                              .as<tesseract::command_language::StateWaypointPoly>()
                                              .getPosition();
  Eigen::Array<bool, Eigen::Dynamic, 1> moving = Eigen::Array<bool, Eigen::Dynamic, 1>::Constant(num_joints, false);
  for (std::size_t i = 0; i < flattened.size(); ++i)
  {
    const auto& swp = flattened[i]
                          .get()
                          .as<tesseract::command_language::MoveInstructionPoly>()
                          .getWaypoint()
                          .as<tesseract::command_language::StateWaypointPoly>();
    if (swp.getPosition().size() != num_joints)
    {
      TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, waypoint {} has {} positions for a group of {} joints.",
                          i,
                          swp.getPosition().size(),
                          num_joints);
      return false;
    }

    if (!swp.getPosition().allFinite())
    {
      TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, waypoint {} has a position that is not finite.", i);
      return false;
    }

    // Waypoints without joint ids are taken to be in the group's order
    if (!swp.getJointIds().empty() && swp.getJointIds() != group_joint_ids)
    {
      TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, waypoint {} joint ids differ from group '{}' in name or "
                          "order.",
                          i,
                          manip_info.manipulator);
      return false;
    }

    // Exact, since any motion at all reaches the core's tangent
    moving = moving || (swp.getPosition().array() != first_position.array());
  }

  // A zero limit locks its joint, which is harmless on a joint the program never moves. On one that it moves at all the
  // core divides by the joint's tangent component and stalls or never terminates, so the program cannot be timed
  for (Eigen::Index j = 0; j < num_joints; ++j)
  {
    if (!moving[j] || (max_velocity[j] > 0.0 && max_acceleration[j] > 0.0))
      continue;

    TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, the program moves joint '{}', whose tighter {} limit is "
                        "zero.",
                        group_joint_ids[static_cast<std::size_t>(j)].name(),
                        !(max_velocity[j] > 0.0) ? "velocity" : "acceleration");
    return false;
  }

  InstructionsTrajectory trajectory(flattened);
  const auto num_points = static_cast<std::size_t>(trajectory.size());
  const std::size_t last = num_points - 1;

  // A waypoint within min_angle_change of the last kept point in every joint repeats it
  // (https://github.com/tobiaskunz/trajectories/issues/3), so the path gets one point per run of such waypoints, and
  // the output keeps one waypoint per path point
  const double min_angle_change = ci_profile->min_angle_change;
  const auto repeats = [min_angle_change](const Eigen::VectorXd& a, const Eigen::VectorXd& b) {
    return !((a - b).array().abs() > min_angle_change).any();
  };
  std::vector<Eigen::VectorXd> points;
  std::vector<std::size_t> kept;
  for (std::size_t p = 0; p < num_points; ++p)
  {
    const Eigen::VectorXd& position = trajectory.getPosition(static_cast<Eigen::Index>(p));
    if (p == 0 || !repeats(position, points.back()))
    {
      points.push_back(position);
      kept.push_back(p);
    }
  }

  // The goal is the last waypoint, so a final run keeps its last waypoint instead of its first
  if (kept.back() != last)
  {
    const Eigen::VectorXd& goal = trajectory.getPosition(static_cast<Eigen::Index>(last));
    if (points.size() > 1)
    {
      // The goal replaces the last kept point, and so does any point before that it then repeats, down to the point
      // after the start
      std::size_t first_replaced = points.size() - 1;
      while (first_replaced > 1 && repeats(points[first_replaced - 1], goal))
        --first_replaced;

      // Dropping earlier waypoints for the goal must not move other instructions, such as I/O, ahead of the motion
      if (!hasInstructionsBetween(composite_instruction, flattened, kept[first_replaced], last))
      {
        points.resize(first_replaced);
        kept.resize(first_replaced);
        points.push_back(goal);
        kept.push_back(last);
      }
    }
    else if ((goal.array() != points.front().array()).any())
    {
      // Every waypoint is within min_angle_change of the start, but the motion still ends somewhere else
      points.push_back(goal);
      kept.push_back(last);
    }
  }

  // The motion into path point j stands for the moves merged into it, each kept or dropped after kept[j - 1], and
  // takes the lowest of their factors; the last point also stands for the moves after it, which a goal that cannot
  // replace it leaves dropped. Entry 0 holds the composite profile's factors, which the path ignores
  std::vector<totg::LimitScale> point_scales(
      kept.size(), { ci_profile->max_velocity_scaling_factor, ci_profile->max_acceleration_scaling_factor });
  for (std::size_t j = 1; j < kept.size(); ++j)
  {
    const std::size_t merged_end = (j + 1 == kept.size()) ? last : kept[j];
    point_scales[j] = move_scales[kept[j]];
    for (std::size_t i = kept[j - 1] + 1; i <= merged_end; ++i)
      point_scales[j] = min(point_scales[j], move_scales[i]);
  }

  // The profile can ask to start at the first waypoint's velocity, or end at the last one's, each along the path's
  // direction there and within the limits of the motion there; the trajectory then starts or ends at its part along
  // that direction. The goal carries the end velocity even where it was merged into the waypoint before it
  const std::optional<double> start_path_velocity =
      ci_profile->use_start_velocity ?
          boundaryPathVelocity(trajectory.getVelocity(static_cast<Eigen::Index>(kept.front())),
                               points,
                               max_velocity * point_scales[std::min<std::size_t>(1, point_scales.size() - 1)].velocity,
                               true) :
          0.0;
  if (!start_path_velocity)
    return false;
  const std::optional<double> end_path_velocity =
      ci_profile->use_end_velocity ? boundaryPathVelocity(trajectory.getVelocity(static_cast<Eigen::Index>(last)),
                                                          points,
                                                          max_velocity * point_scales.back().velocity,
                                                          false) :
                                     0.0;
  if (!end_path_velocity)
    return false;

  // Nothing moves; the start stays, as callers that prepend a start waypoint remove the first again
  if (points.size() == 1)
  {
    TESSERACT_LOG_DEBUG("Trajectory is parameterized with 0.0 dynamics since it only contains a single distinct "
                        "waypoint.");
    trajectory.setData(static_cast<Eigen::Index>(kept.front()),
                       Eigen::VectorXd::Zero(num_joints),
                       Eigen::VectorXd::Zero(num_joints),
                       0);
    rebuildProgram(composite_instruction, flattened, kept);
    return true;
  }

  // A corner that turns back, or is too sharp to blend at a size the integration resolves, is passed at rest: the path
  // is cut there, and each piece is at rest at its cuts
  std::vector<std::size_t> cuts{ 0 };
  for (std::size_t i = 1; i + 1 < points.size(); ++i)
  {
    if (stopsAtCorner(points[i - 1], points[i], points[i + 1], ci_profile->path_tolerance))
      cuts.push_back(i);
  }
  cuts.push_back(points.size() - 1);

  std::vector<std::unique_ptr<totg::Trajectory>> pieces;
  for (std::size_t k = 0; k + 1 < cuts.size(); ++k)
  {
    const auto piece_begin = points.begin() + static_cast<std::ptrdiff_t>(cuts[k]);
    const auto piece_end = points.begin() + static_cast<std::ptrdiff_t>(cuts[k + 1]) + 1;
    const auto scales_begin = point_scales.begin() + static_cast<std::ptrdiff_t>(cuts[k]);
    const auto scales_end = point_scales.begin() + static_cast<std::ptrdiff_t>(cuts[k + 1]) + 1;
    const totg::Path path(std::list<Eigen::VectorXd>(piece_begin, piece_end),
                          ci_profile->path_tolerance,
                          std::vector<totg::LimitScale>(scales_begin, scales_end));
    pieces.push_back(std::make_unique<totg::Trajectory>(path,
                                                        max_velocity,
                                                        max_acceleration,
                                                        0.001,
                                                        k == 0 ? *start_path_velocity : 0.0,
                                                        k + 2 == cuts.size() ? *end_path_velocity : 0.0));
    if (!pieces.back()->isValid())
    {
      TESSERACT_LOG_ERROR("Unable to parameterize trajectory.");
      return false;
    }
  }

  // Every piece is timed, and every waypoint to insert made, before any waypoint is written, so a failure leaves them
  // as they were. Each piece starts where the one before stops; the waypoint they share takes the later piece's state,
  // at rest, with the acceleration of the side accelerationFromBefore takes
  std::vector<totg::Trajectory::PointState> states;
  states.reserve(kept.size());
  double time_offset{ 0 };
  for (std::size_t k = 0; k < pieces.size(); ++k)
  {
    std::optional<std::vector<totg::Trajectory::PointState>> piece_states = pieces[k]->getPointStates(time_offset);
    if (!piece_states)
    {
      TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, the motion from waypoint {} to {} cannot be timed",
                          kept[cuts[k]],
                          kept[cuts[k + 1]]);
      return false;
    }
    if (!states.empty())
    {
      if (accelerationFromBefore(point_scales[cuts[k]], point_scales[cuts[k] + 1]))
        piece_states->front().acceleration = states.back().acceleration;
      states.pop_back();
    }
    states.insert(
        states.end(), std::make_move_iterator(piece_states->begin()), std::make_move_iterator(piece_states->end()));
    time_offset += pieces[k]->getDuration();
  }
  assert(states.size() == kept.size());

  // Each interval between the waypoints kept is split into equal parts, a waypoint at each split
  Insertions inserted;
  if (ci_profile->upsample_dt > 0.0 || ci_profile->upsample_num_waypoints > 0)
  {
    std::vector<double> intervals;
    intervals.reserve(kept.size() - 1);
    for (std::size_t j = 1; j < kept.size(); ++j)
      intervals.push_back(states[j].time - states[j - 1].time);
    const std::vector<std::size_t> parts =
        (ci_profile->upsample_dt > 0.0) ?
            totg::splitIntervalsWithin(intervals, ci_profile->upsample_dt) :
            totg::splitIntervalsInto(intervals, static_cast<std::size_t>(ci_profile->upsample_num_waypoints) - 1);

    // Times start + k * part increase only if a part is longer than their rounding, which a split at
    // splitIntervalsWithin's cap is not. Every interval is checked before any waypoint is made, so one that fails does
    // so before another's waypoints are allocated
    for (std::size_t j = 1; j < kept.size(); ++j)
    {
      const double end = states[j].time;
      const double part = intervals[j - 1] / static_cast<double>(parts[j - 1]);
      if (parts[j - 1] > 1 && !(part > 4.0 * (std::nextafter(end, std::numeric_limits<double>::infinity()) - end)))
      {
        TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, waypoints inserted from waypoint {} to {} would be {} "
                            "apart in time, which cannot be timed apart near {}",
                            kept[j - 1],
                            kept[j],
                            part,
                            end);
        return false;
      }
    }

    // Each inserted waypoint is a copy of the move it precedes, read from the piece that holds its interval, which
    // starts at its first waypoint's time
    for (std::size_t k = 0; k < pieces.size(); ++k)
    {
      const totg::Trajectory& piece = *pieces[k];
      const double piece_start = states[cuts[k]].time;
      for (std::size_t j = cuts[k] + 1; j <= cuts[k + 1]; ++j)
      {
        const std::size_t num_parts = parts[j - 1];
        if (num_parts < 2)
          continue;

        const double start = states[j - 1].time;
        const double part = intervals[j - 1] / static_cast<double>(num_parts);
        const tesseract::command_language::InstructionPoly& next = flattened[kept[j]].get();
        const boost::uuids::uuid next_uuid = next.as<tesseract::command_language::MoveInstructionPoly>().getUUID();
        std::vector<tesseract::command_language::InstructionPoly>& before_next = inserted[&next];
        before_next.reserve(num_parts - 1);
        for (std::size_t s = 1; s < num_parts; ++s)
        {
          const double time = start + (static_cast<double>(s) * part);
          const totg::PathData data = piece.getPathData(time - piece_start);
          tesseract::command_language::InstructionPoly copy(next);
          auto& move = copy.as<tesseract::command_language::MoveInstructionPoly>();
          move.regenerateUUID();
          if (move.getParentUUID().is_nil())
            move.setParentUUID(next_uuid);
          auto& waypoint = move.getWaypoint().as<tesseract::command_language::StateWaypointPoly>();
          waypoint.setPosition(piece.getPosition(data));
          waypoint.setVelocity(piece.getVelocity(data));
          waypoint.setAcceleration(piece.getAcceleration(data));
          waypoint.setEffort(Eigen::VectorXd());
          waypoint.setTime(time);
          before_next.push_back(std::move(copy));
        }
      }
    }
  }

  writePointStates(trajectory, kept, states);

  rebuildProgram(composite_instruction, flattened, kept, std::move(inserted));
  return true;
}

namespace totg
{
class LinearPathSegment : public PathSegment
{
public:
  LinearPathSegment(const Eigen::VectorXd& start, const Eigen::VectorXd& end)
    : PathSegment((end - start).norm()), end_(end), start_(start), tangent_((end_ - start_) / length_)
  {
  }

  Eigen::VectorXd getConfig(double s) const override
  {
    s /= length_;
    s = std::max(0.0, std::min(1.0, s));
    return (1.0 - s) * start_ + s * end_;
  }

  void getTangent(double /* s */, Eigen::VectorXd& tangent) const override { tangent = tangent_; }

  void getCurvature(double /* s */, Eigen::VectorXd& curvature) const override { curvature.setZero(start_.size()); }

  std::list<double> getSwitchingPoints() const override { return {}; }

  std::unique_ptr<PathSegment> clone() const override { return std::make_unique<LinearPathSegment>(*this); }

private:
  Eigen::VectorXd end_;
  Eigen::VectorXd start_;
  Eigen::VectorXd tangent_;
};

class CircularPathSegment : public PathSegment
{
public:
  CircularPathSegment(const Eigen::VectorXd& start,
                      const Eigen::VectorXd& intersection,
                      const Eigen::VectorXd& end,
                      double max_deviation)
  {
    const std::optional<CornerBlend> blend = cornerBlend(start, intersection, end, max_deviation);
    if (!blend)
    {
      length_ = 0.0;
      radius = 1.0;
      center = intersection;
      x = Eigen::VectorXd::Zero(start.size());
      y = Eigen::VectorXd::Zero(start.size());
      return;
    }

    radius = blend->radius;
    length_ = blend->angle * radius;

    center =
        intersection + (blend->end_direction - blend->start_direction).normalized() * radius / cos(0.5 * blend->angle);
    x = (intersection - blend->distance * blend->start_direction - center).normalized();
    y = blend->start_direction;
  }

  Eigen::VectorXd getConfig(double s) const override
  {
    const double angle = (s + start_) / radius;
    return center + radius * (x * cos(angle) + y * sin(angle));
  }

  void getTangent(double s, Eigen::VectorXd& tangent) const override
  {
    const double angle = (s + start_) / radius;
    tangent = -x * sin(angle) + y * cos(angle);
  }

  void getCurvature(double s, Eigen::VectorXd& curvature) const override
  {
    const double angle = (s + start_) / radius;
    curvature = (-1.0 / radius) * (x * cos(angle) + y * sin(angle));
  }

  void getTangentAndCurvature(double s, Eigen::VectorXd& tangent, Eigen::VectorXd& curvature) const override
  {
    const double angle = (s + start_) / radius;
    const double sin_angle = sin(angle);
    const double cos_angle = cos(angle);
    tangent = -x * sin_angle + y * cos_angle;
    curvature = (-1.0 / radius) * (x * cos_angle + y * sin_angle);
  }

  std::list<double> getSwitchingPoints() const override
  {
    std::list<double> switching_points;
    const Eigen::Index dim = x.size();
    for (Eigen::Index i = 0; i < dim; ++i)
    {
      double switching_angle = atan2(y[i], x[i]);
      if (switching_angle < 0.0)
      {
        switching_angle += M_PI;
      }
      const double switching_point = switching_angle * radius;
      // A point exactly at the start of a second half is the whole arc's middle, which is a segment end already
      if ((start_ == 0.0 || start_ < switching_point) && switching_point < start_ + length_)
      {
        switching_points.push_back(switching_point - start_);
      }
    }
    switching_points.sort();
    return switching_points;
  }

  std::unique_ptr<PathSegment> clone() const override { return std::make_unique<CircularPathSegment>(*this); }

  /**
   * @brief The halves before and after the arc's middle, each half its length, which evaluate with this arc's own
   * formulas
   */
  std::pair<std::unique_ptr<PathSegment>, std::unique_ptr<PathSegment>> split() const
  {
    const double half = length_ / 2.0;
    auto first = std::make_unique<CircularPathSegment>(*this);
    first->length_ = half;
    auto second = std::make_unique<CircularPathSegment>(*this);
    second->length_ = half;
    second->start_ = start_ + half;
    return { std::move(first), std::move(second) };
  }

private:
  /** @brief The arc length along the whole arc at which this segment starts, nonzero on a second half */
  double start_{ 0.0 };
  double radius;
  Eigen::VectorXd center;
  Eigen::VectorXd x;
  Eigen::VectorXd y;
};

Path::Path(const std::list<Eigen::VectorXd>& path, double max_deviation, const std::vector<LimitScale>& limit_scales)
{
  if (path.size() < 2)
    throw std::invalid_argument("A TOTG path needs at least two waypoints, got " + std::to_string(path.size()));
  // Every segment subtracts whole waypoints, so each needs the first one's size. A waypoint that is not finite gives a
  // path length that is not finite, whose end the integration never reaches
  const Eigen::Index size = path.front().size();
  std::size_t index{ 0 };
  for (const Eigen::VectorXd& waypoint : path)
  {
    if (waypoint.size() != size)
      throw std::invalid_argument("A TOTG path needs waypoints of one size, waypoint " + std::to_string(index) +
                                  " has size " + std::to_string(waypoint.size()) + ", waypoint 0 has size " +
                                  std::to_string(size));
    if (!waypoint.allFinite())
      throw std::invalid_argument("A TOTG path needs finite waypoints, waypoint " + std::to_string(index) + " is not");
    ++index;
  }
  if (!limit_scales.empty())
  {
    if (limit_scales.size() != path.size())
      throw std::invalid_argument("A TOTG path needs one limit scale per waypoint, got " +
                                  std::to_string(limit_scales.size()) + " for " + std::to_string(path.size()) +
                                  " waypoints");
    for (std::size_t i = 1; i < limit_scales.size(); ++i)
    {
      const LimitScale& scale = limit_scales[i];
      if (!std::isfinite(scale.velocity) || !(scale.velocity > 0.0) || !std::isfinite(scale.acceleration) ||
          !(scale.acceleration > 0.0))
        throw std::invalid_argument("The TOTG limit scale of waypoint " + std::to_string(i) +
                                    " must be finite and positive");
    }
  }
  const auto scaleInto = [&limit_scales](std::size_t i) {
    return limit_scales.empty() ? LimitScale{} : limit_scales[i];
  };
  auto path_iterator1 = path.begin();
  auto path_iterator2 = path_iterator1;
  ++path_iterator2;
  std::list<Eigen::VectorXd>::const_iterator path_iterator3;
  Eigen::VectorXd start_config = *path_iterator1;
  mapping_.reserve(path.size());
  mapping_.push_back(0);
  blended_.push_back(false);
  double l{ 0 };
  // No zero-length segment has a direction, so none is stored. A line that no blend follows is kept at any positive
  // length, so a goal a hair away is still reached; one that a blend follows only when longer than 1e-6
  const auto add_segment = [this, &l](std::unique_ptr<PathSegment> segment, const LimitScale& limit_scale) {
    const double length = segment->getLength();
    if (length != 0.0)
    {
      segment->limit_scale_ = limit_scale;
      l += length;
      path_segments_.push_back(std::move(segment));
    }
  };
  std::size_t i{ 1 };
  for (; path_iterator2 != path.end(); ++i)
  {
    path_iterator3 = path_iterator2;
    ++path_iterator3;
    if (path_iterator3 != path.end() && turnsBack(*path_iterator1, *path_iterator2, *path_iterator3))
      has_reversal_ = true;

    if (max_deviation > 0.0 && path_iterator3 != path.end())
    {
      auto blend_segment = std::make_unique<CircularPathSegment>(0.5 * (*path_iterator1 + *path_iterator2),
                                                                 *path_iterator2,
                                                                 0.5 * (*path_iterator2 + *path_iterator3),
                                                                 max_deviation);
      const LimitScale into = scaleInto(i);
      Eigen::VectorXd end_config = blend_segment->getConfig(0.0);
      if ((end_config - start_config).norm() > 0.000001)
        add_segment(std::make_unique<LinearPathSegment>(start_config, end_config), into);
      const double blend_length = blend_segment->getLength();
      start_config = blend_segment->getConfig(blend_length);
      // A blend whose arithmetic overflows can have a finite length and ends that are not finite. Every other segment
      // end is a waypoint or a blend end
      if (!end_config.allFinite() || !start_config.allFinite())
        throw std::invalid_argument("A TOTG path needs blends with finite ends, the blend at waypoint " +
                                    std::to_string(mapping_.size()) + " has an end that is not");

      mapping_.push_back(l + (blend_length / 2.0));
      blended_.push_back(blend_length > 0.0);
      // A blend between motions with different factors is split at its middle, where the waypoint lies, so each half
      // takes the factors of the motion it belongs to. Tangent and curvature are continuous there, so only the factors
      // step, at exactly getMapping()[i]
      const LimitScale out = scaleInto(i + 1);
      if (into == out)
      {
        add_segment(std::move(blend_segment), into);
      }
      else
      {
        auto [first, second] = blend_segment->split();
        add_segment(std::move(first), into);
        add_segment(std::move(second), out);
      }
    }
    else
    {
      add_segment(std::make_unique<LinearPathSegment>(start_config, *path_iterator2), scaleInto(i));
      mapping_.push_back(l);
      blended_.push_back(false);
      start_config = *path_iterator2;
    }
    path_iterator1 = path_iterator2;
    ++path_iterator2;
  }
  assert(mapping_.size() == path.size());
  if (path_segments_.empty())
    throw std::invalid_argument("A TOTG path needs waypoints that do not all coincide");
  // Finite waypoints far enough apart still overflow a line's length, and finite lengths their sum
  if (!std::isfinite(l))
    throw std::invalid_argument("A TOTG path needs a finite length, got " + std::to_string(l));

  // Create list of switching point candidates, calculate total path length and
  // absolute positions of path segments
  const PathSegment* previous = nullptr;
  // The velocity factor of the last segment that starts before length_, which getLimitScale reads just short of it
  double velocity_before{ 0 };
  for (std::unique_ptr<PathSegment>& path_segment : path_segments_)
  {
    path_segment->position_ = length_;
    if (previous != nullptr)
    {
      if (!(previous->limit_scale_ == path_segment->limit_scale_))
        limit_steps_.push_back(length_);
      // A segment too short to move length_ on starts where the next one does, whose factors a lookup there reads
      if (previous->position_ < length_)
        velocity_before = previous->limit_scale_.velocity;
      if (!velocity_limit_steps_.empty() && velocity_limit_steps_.back() == length_)
        velocity_limit_steps_.pop_back();
      if (velocity_before != path_segment->limit_scale_.velocity)
        velocity_limit_steps_.push_back(length_);
    }
    previous = path_segment.get();
    std::list<double> local_switching_points = path_segment->getSwitchingPoints();
    for (const auto& local_switching_point : local_switching_points)
    {
      switching_points_.emplace_back(length_ + local_switching_point, false);
    }
    length_ += path_segment->getLength();
    while (!switching_points_.empty() && switching_points_.back().first >= length_)
      switching_points_.pop_back();
    switching_points_.emplace_back(length_, true);
  }
  switching_points_.pop_back();
  for (const auto& [switching_path_pos, discontinuity] : switching_points_)
  {
    if (discontinuity)
      segment_ends_.push_back(switching_path_pos);
  }
  cursor_ = path_segments_.begin();
}

Path::Path(const Path& path)
  : length_(path.length_)
  , mapping_(path.mapping_)
  , blended_(path.blended_)
  , switching_points_(path.switching_points_)
  , segment_ends_(path.segment_ends_)
  , has_reversal_(path.has_reversal_)
  , limit_steps_(path.limit_steps_)
  , velocity_limit_steps_(path.velocity_limit_steps_)
{
  for (const std::unique_ptr<PathSegment>& path_segment : path.path_segments_)
    path_segments_.emplace_back(path_segment->clone());
  cursor_ = path_segments_.begin();
}

double Path::getLength() const { return length_; }

const std::vector<double>& Path::getMapping() const { return mapping_; }

bool Path::isBlended(std::size_t i) const { return blended_.at(i); }

LimitScale Path::getLimitScale(double s) const { return getPathSegment(s)->limit_scale_; }

SegmentPosition Path::getSegmentPosition(double s) const
{
  const PathSegment* path_segment = getPathSegment(s);
  return { path_segment, s };
}

bool Path::isLimitStep(double s) const { return std::binary_search(limit_steps_.begin(), limit_steps_.end(), s); }

bool Path::coincidesWithLimitStep(double s) const
{
  const auto next = std::lower_bound(limit_steps_.begin(), limit_steps_.end(), s);
  return (next != limit_steps_.end() && coincide(s, *next)) ||
         (next != limit_steps_.begin() && coincide(s, *std::prev(next)));
}

bool Path::isVelocityLimitStep(double s) const
{
  return std::binary_search(velocity_limit_steps_.begin(), velocity_limit_steps_.end(), s);
}

double Path::getNextVelocityLimitStep(double s) const
{
  const auto next = std::upper_bound(velocity_limit_steps_.begin(), velocity_limit_steps_.end(), s);
  return next == velocity_limit_steps_.end() ? std::numeric_limits<double>::infinity() : *next;
}

PathSegment* Path::getPathSegment(double& s) const
{
  // Find the last segment that starts at or before s, resuming from the last one found. The start positions are running
  // sums of lengths, so s >= position holds on a prefix of the segments for any s, NaN included, and this finds the
  // segment a scan from the first one finds
  auto it = cursor_;
  while (it != path_segments_.begin() && !(s >= (*it)->position_))
    --it;
  auto next = it;
  ++next;
  while (next != path_segments_.end() && s >= (*next)->position_)
  {
    it = next;
    ++next;
  }
  cursor_ = it;
  s -= (*it)->position_;
  return (*it).get();
}

Eigen::VectorXd Path::getConfig(double s) const
{
  const PathSegment* path_segment = getPathSegment(s);
  return path_segment->getConfig(s);
}

Eigen::VectorXd Path::getTangent(double s) const
{
  Eigen::VectorXd tangent;
  getTangent(s, tangent);
  return tangent;
}

Eigen::VectorXd Path::getCurvature(double s) const
{
  Eigen::VectorXd curvature;
  getCurvature(s, curvature);
  return curvature;
}

void Path::getTangent(double s, Eigen::VectorXd& tangent) const
{
  const PathSegment* path_segment = getPathSegment(s);
  path_segment->getTangent(s, tangent);
}

void Path::getCurvature(double s, Eigen::VectorXd& curvature) const
{
  const PathSegment* path_segment = getPathSegment(s);
  path_segment->getCurvature(s, curvature);
}

void Path::getTangentAndCurvature(double s, Eigen::VectorXd& tangent, Eigen::VectorXd& curvature) const
{
  const PathSegment* path_segment = getPathSegment(s);
  path_segment->getTangentAndCurvature(s, tangent, curvature);
}

double Path::getNextSwitchingPoint(double s, bool& discontinuity) const
{
  auto it = switching_points_.begin();
  while (it != switching_points_.end() && it->first <= s)
  {
    ++it;
  }
  if (it == switching_points_.end())
  {
    discontinuity = true;
    return length_;
  }
  discontinuity = it->second;
  return it->first;
}

const std::list<std::pair<double, bool>>& Path::getSwitchingPoints() const& { return switching_points_; }

std::list<std::pair<double, bool>> Path::getSwitchingPoints() const&& { return switching_points_; }

const std::vector<double>& Path::getSegmentEnds() const& { return segment_ends_; }

std::vector<double> Path::getSegmentEnds() const&& { return segment_ends_; }

bool Path::hasReversal() const { return has_reversal_; }

Trajectory::Trajectory(const Path& path,
                       const Eigen::VectorXd& max_velocity,
                       const Eigen::VectorXd& max_acceleration,  // NOLINT
                       double time_step,
                       double start_path_velocity,
                       double end_path_velocity)
  : path_(path)
  , max_velocity_(max_velocity)
  , max_acceleration_(max_acceleration)
  , joint_num_(max_velocity.size())
  , time_step_(time_step)
{
  trajectory_.emplace_back(0.0, 0.0);

  // A non-positive step never advances the integration
  if (!(time_step_ > 0.0))
  {
    valid_ = false;
    TESSERACT_LOG_ERROR("Trajectory time step must be greater than zero, got {}", time_step_);
    return;
  }

  // The limits are read for every dimension of the path, which has a segment
  const Eigen::Index dimension = path_.getConfig(0.0).size();
  if (max_velocity_.size() != dimension || max_acceleration_.size() != dimension)
  {
    valid_ = false;
    TESSERACT_LOG_ERROR("Trajectory needs one velocity and one acceleration limit per path dimension ({}), got {} "
                        "and {}",
                        dimension,
                        max_velocity_.size(),
                        max_acceleration_.size());
    return;
  }
  acceleration_over_tangent_.resize(dimension);
  curvature_over_tangent_.resize(dimension);

  // The path velocity must reach zero where the path turns back, which the integration does not model
  if (path_.hasReversal())
  {
    valid_ = false;
    TESSERACT_LOG_ERROR("Trajectory path turns back on itself; split it there and time the pieces from rest to rest");
    return;
  }

  // A boundary velocity must be finite, not negative, and within the limit at its end of the path; within rounding of
  // the limit it is the limit
  const auto boundary_velocity =
      [this](double path_vel, double path_pos, const char* boundary) -> std::optional<double> {
    if (!(path_vel >= 0.0) || !std::isfinite(path_vel))
    {
      TESSERACT_LOG_ERROR("Trajectory {} path velocity must be finite and not negative, got {}", boundary, path_vel);
      return std::nullopt;
    }
    if (path_vel == 0.0)
      return path_vel;
    const double limit = getMaxPathVelocity(path_pos);
    if (path_vel > limit * (1.0 + 1e-12))
    {
      const LimitScale scale = readPath(path_pos, false);
      const Eigen::VectorXd& tangent = tangent_buffer_;
      const auto [velocity_limit, joint] = velocityLimitAlong(tangent, max_velocity_, scale.velocity);
      if (joint >= 0 && velocity_limit <= limit)
        TESSERACT_LOG_ERROR("Trajectory {} path velocity {} exceeds the limit {} at the {} of the path, where joint {} "
                            "would move at {} against its velocity limit {}",
                            boundary,
                            path_vel,
                            limit,
                            boundary,
                            joint,
                            path_vel * std::abs(tangent[joint]),
                            max_velocity_[joint] * scale.velocity);
      else
        TESSERACT_LOG_ERROR(
            "Trajectory {} path velocity {} exceeds the acceleration limit {} there", boundary, path_vel, limit);
      return std::nullopt;
    }
    return std::min(path_vel, limit);
  };

  // The first step, built at rest, takes the start velocity once that is valid
  const std::optional<double> start = boundary_velocity(start_path_velocity, 0.0, "start");
  const std::optional<double> end =
      start ? boundary_velocity(end_path_velocity, path_.getLength(), "end") : std::nullopt;
  if (!start || !end)
  {
    valid_ = false;
    return;
  }
  trajectory_.front().path_vel_ = *start;
  end_path_velocity = *end;

  double after_acceleration = getMinMaxPathAcceleration(0.0, trajectory_.front().path_vel_, true);
  bool stopped_at_step_down{ false };
  // Whether the passes start at a switching point where a joint's tangent vanishes: the pass from the path's start
  // does not
  bool zero_tangent{ false };
  while (valid_ && !integrateForward(trajectory_, after_acceleration, stopped_at_step_down, zero_tangent) && valid_)
  {
    double before_acceleration{ NAN };
    TrajectoryStep switching_point;
    // A pass stopped on a step down ends on it. The search looks past its start, so it starts just short of the step,
    // which is then a candidate
    const double search_from =
        stopped_at_step_down ? justBelow(trajectory_.back().path_pos_) : trajectory_.back().path_pos_;
    if (getNextSwitchingPoint(
            search_from, stopped_at_step_down, switching_point, before_acceleration, after_acceleration, zero_tangent))
    {
      break;
    }
    integrateBackward(
        trajectory_, switching_point.path_pos_, switching_point.path_vel_, before_acceleration, zero_tangent);
  }

  // From an end velocity the forward pass reaches, the backward pass stays below the forward one until they meet. From
  // one above, past a blend it can rise over the limit curve, where its deceleration turns into acceleration, and meet
  // the forward pass on motion no joint can follow. A forward pass that stops short of the end admits no end velocity
  if (valid_ && end_path_velocity > 0.0)
  {
    const TrajectoryStep& reached = trajectory_.back();
    if (reached.path_pos_ != path_.getLength())
    {
      valid_ = false;
      TESSERACT_LOG_ERROR("Trajectory end path velocity {} is out of reach: the forward pass stops at {} of {}",
                          end_path_velocity,
                          reached.path_pos_,
                          path_.getLength());
    }
    else if (end_path_velocity > reached.path_vel_ * (1.0 + 1e-12))
    {
      valid_ = false;
      TESSERACT_LOG_ERROR("Trajectory end path velocity {} is out of reach: the path leaves room for {} at its end",
                          end_path_velocity,
                          reached.path_vel_);
    }
    end_path_velocity = std::min(end_path_velocity, reached.path_vel_);
  }

  if (valid_)
  {
    double before_acceleration = getMinMaxPathAcceleration(path_.getLength(), end_path_velocity, false);
    integrateBackward(trajectory_, path_.getLength(), end_path_velocity, before_acceleration, false);
  }

  if (valid_)
  {
    // Calculate timing
    auto previous = trajectory_.begin();
    auto it = previous;
    it->time_ = 0.0;
    ++it;
    // Each step's path acceleration is constant. It is read off the change in velocity over the step's own duration,
    // which stays accurate on short steps where the change in position cancels. A step too short for that takes it
    // from the nearest step that is not, before it or else after it, within the segment it lies in; a step that starts
    // on a segment end lies in the segment after it. With no such step in its segment, its path acceleration is zero
    const double min_step_duration = 1e-6 * time_step_;
    const std::vector<double>& segment_ends = path_.getSegmentEnds();
    const auto starts_on_segment_end = [&segment_ends](double path_pos) {
      return std::binary_search(segment_ends.begin(), segment_ends.end(), path_pos);
    };

    std::vector<std::list<TrajectoryStep>::iterator> short_steps;
    while (it != trajectory_.end())
    {
      const double step_duration =
          (it->path_pos_ - previous->path_pos_) / ((it->path_vel_ + previous->path_vel_) / 2.0);
      it->time_ = previous->time_ + step_duration;
      if (step_duration > min_step_duration)
        it->path_acc_ = (it->path_vel_ - previous->path_vel_) / step_duration;
      else
        short_steps.push_back(it);
      previous = it;
      ++it;
    }

    std::unordered_set<const TrajectoryStep*> short_set;
    for (const auto step : short_steps)
      short_set.insert(&*step);
    const auto is_short = [&short_set](std::list<TrajectoryStep>::iterator step) {
      return short_set.count(&*step) > 0;
    };
    for (auto step : short_steps)
    {
      auto before = step;
      while (is_short(before) && before != std::next(trajectory_.begin()) &&
             !starts_on_segment_end(std::prev(before)->path_pos_))
        --before;
      auto after = step;
      while (is_short(after) && std::next(after) != trajectory_.end() && !starts_on_segment_end(after->path_pos_))
        ++after;
      if (!is_short(before))
        step->path_acc_ = before->path_acc_;
      else if (!is_short(after))
        step->path_acc_ = after->path_acc_;
    }

    // A stretch of zero path velocity, such as a zero velocity limit on a moving joint gives, is timed as infinite. The
    // first step is timed as 0/0 where it has zero length from rest: the forward pass stores its start twice where its
    // first step crosses the limit curve and its bisection cannot move off the start
    if (!std::isfinite(trajectory_.back().time_))
    {
      valid_ = false;
      const auto first_step = std::next(trajectory_.begin());
      if (first_step->path_pos_ == trajectory_.front().path_pos_ && !std::isfinite(first_step->time_))
        TESSERACT_LOG_ERROR("Trajectory duration is not finite: the first step crosses the limit curve, and the "
                            "bisection to the curve cannot move off the start");
      else
        TESSERACT_LOG_ERROR("Trajectory duration is not finite, a moving joint likely has a zero velocity limit");
    }
  }
}

// Returns true if end of path is reached.
bool Trajectory::getNextSwitchingPoint(double path_pos,
                                       bool resume_at_step_down,
                                       TrajectoryStep& next_switching_point,
                                       double& before_acceleration,
                                       double& after_acceleration,
                                       bool& zero_tangent)
{
  zero_tangent = false;
  TrajectoryStep acceleration_switching_point(path_pos, 0.0);
  bool acceleration_reached_end{ false };
  bool acceleration_discontinuity{ false };
  do  // NOLINT(cppcoreguidelines-avoid-do-while)
  {
    acceleration_reached_end = getNextAccelerationSwitchingPoint(
        acceleration_switching_point.path_pos_, acceleration_switching_point, acceleration_discontinuity);
  } while (!acceleration_reached_end &&
           acceleration_switching_point.path_vel_ > getVelocityMaxPathVelocity(acceleration_switching_point.path_pos_));

  TrajectoryStep velocity_switching_point(path_pos, 0.0);
  double velocity_before_acceleration{ NAN };
  double velocity_after_acceleration{ NAN };
  bool velocity_reached_end{ false };
  do  // NOLINT(cppcoreguidelines-avoid-do-while)
  {
    velocity_reached_end = getNextVelocitySwitchingPoint(velocity_switching_point.path_pos_,
                                                         resume_at_step_down,
                                                         velocity_switching_point,
                                                         velocity_before_acceleration,
                                                         velocity_after_acceleration);
    resume_at_step_down = false;
  } while (
      !velocity_reached_end && velocity_switching_point.path_pos_ <= acceleration_switching_point.path_pos_ &&
      (velocity_switching_point.path_vel_ > getAccelerationMaxPathVelocity(velocity_switching_point.path_pos_ - EPS) ||
       velocity_switching_point.path_vel_ > getAccelerationMaxPathVelocity(velocity_switching_point.path_pos_ + EPS)));

  if (acceleration_reached_end && velocity_reached_end)
  {
    return true;
  }

  if (!acceleration_reached_end &&
      (velocity_reached_end || acceleration_switching_point.path_pos_ <= velocity_switching_point.path_pos_))
  {
    next_switching_point = acceleration_switching_point;
    // Off a discontinuity, the acceleration search finds only points where a joint's tangent vanishes (Kunz and
    // Stilman 2012, (39))
    zero_tangent = !acceleration_discontinuity;
    if (acceleration_discontinuity)
    {
      leaveDiscontinuity(next_switching_point, before_acceleration, after_acceleration);
    }
    else
    {
      // Off a discontinuity the limit curve is continuous at the switching point and not differentiable, and both
      // passes leave it at zero path acceleration (Kunz and Stilman 2012, Section VII-A.2)
      before_acceleration = 0.0;
      after_acceleration = 0.0;
    }
    return false;
  }

  next_switching_point = velocity_switching_point;
  before_acceleration = velocity_before_acceleration;
  after_acceleration = velocity_after_acceleration;
  return false;
}

bool Trajectory::getNextAccelerationSwitchingPoint(double path_pos,
                                                   TrajectoryStep& next_switching_point,
                                                   bool& discontinuity)
{
  double switching_path_pos = path_pos;
  double switching_path_vel{ NAN };
  while (true)
  {
    discontinuity = false;
    switching_path_pos = path_.getNextSwitchingPoint(switching_path_pos, discontinuity);

    if (switching_path_pos > path_.getLength() - EPS)
    {
      return true;
    }

    // A switching point that coincides with a limit step is that step, whose own test and reads cover it
    if (!discontinuity && path_.coincidesWithLimitStep(switching_path_pos))
      continue;

    // Each side is read the distance readOffsets gives inside it, its derivative twice as far inside, so that each
    // read is one-sided: it lies between this switching point and the neighbouring one on its side
    const auto [h_before, h_after] = readOffsets(switching_path_pos);
    if (discontinuity)
    {
      // The switching velocity is the smaller of the limits on each side at the discontinuity itself, the side before
      // it ending just short of it (Kunz and Stilman 2012, (38)): read inside a side, a steep curve lies above its
      // value at the discontinuity. At a limit step these are the limits of the combined curve, so the switching
      // velocity is within the velocity limit at the step; elsewhere those of the acceleration curve, whose switching
      // points on the velocity curve the velocity search finds. The path accelerations are left to leaveDiscontinuity,
      // which also lowers the switching velocity where the first steps of the passes from it need that
      const bool limit_step = path_.isLimitStep(switching_path_pos);
      const double just_before = justBelow(switching_path_pos);
      const double before_path_vel =
          limit_step ? getMaxPathVelocity(just_before) : getAccelerationMaxPathVelocity(just_before);
      const double after_path_vel =
          limit_step ? getMaxPathVelocity(switching_path_pos) : getAccelerationMaxPathVelocity(switching_path_pos);
      switching_path_vel = std::min(before_path_vel, after_path_vel);
      if (limit_step)
      {
        // Kunz & Stilman (38) on the combined limit curve: a step up is a switching point where the side before it is
        // a sink, a step down where the side after it is a source or singular. The step-down test departs from (38),
        // which asks for a source through the maximum acceleration: singular points, which occur on the velocity
        // curve, are switching points too, and the minimum acceleration, compared with <=, finds them. On the
        // acceleration curve the minimum and maximum accelerations agree, so the two tests differ by rounding only.
        // Equal values on the two sides are no step: the limit curve is continuous there, as where only the velocity
        // factor changes at a split blend's middle and the acceleration curve is the lower one on both sides, and a
        // joint whose tangent vanishes there can still make it a switching point. By the definition of Section VII it
        // is one where the curve turns from a sink before it to a source after it, the test a discontinuity without a
        // step takes. Where the velocity curve binds on both sides, the step changes only the acceleration factor; the
        // velocity search, which skips only velocity limit steps, tests that segment end as well
        const double slope_before = getMaxPathVelocityDeriv(switching_path_pos - (2.0 * h_before), h_before);
        const double slope_after = getMaxPathVelocityDeriv(switching_path_pos + (2.0 * h_after), h_after);
        const bool up = before_path_vel < after_path_vel &&
                        getMinMaxPhaseSlope(switching_path_pos - h_before, switching_path_vel, false) > slope_before;
        const bool down = before_path_vel > after_path_vel &&
                          getMinMaxPhaseSlope(switching_path_pos + h_after, switching_path_vel, false) <= slope_after;
        const bool turns =
            before_path_vel == after_path_vel &&
            getMinMaxPhaseSlope(switching_path_pos - h_before, switching_path_vel, false) > slope_before &&
            getMinMaxPhaseSlope(switching_path_pos + h_after, switching_path_vel, true) < slope_after;
        if (up || down || turns)
          break;
      }
      else if ((before_path_vel > after_path_vel ||
                getMinMaxPhaseSlope(switching_path_pos - h_before, switching_path_vel, false) >
                    getAccelerationMaxPathVelocityDeriv(switching_path_pos - (2.0 * h_before), h_before)) &&
               (before_path_vel < after_path_vel ||
                getMinMaxPhaseSlope(switching_path_pos + h_after, switching_path_vel, true) <
                    getAccelerationMaxPathVelocityDeriv(switching_path_pos + (2.0 * h_after), h_after)))
      {
        break;
      }
    }
    else
    {
      switching_path_vel = getAccelerationMaxPathVelocity(switching_path_pos);

      if (getAccelerationMaxPathVelocityDeriv(switching_path_pos - h_before, h_before) < 0.0 &&
          getAccelerationMaxPathVelocityDeriv(switching_path_pos + h_after, h_after) > 0.0)
      {
        break;
      }
    }
  }

  next_switching_point = TrajectoryStep(switching_path_pos, switching_path_vel);
  return false;
}

namespace
{
/** @brief The end of an integration step */
struct StepEnd
{
  double pos{ 0 };
  double vel{ 0 };
  /** @brief The end of the step before it is ended on a segment end or the path's end, on the same line */
  double whole_pos{ 0 };
  double whole_vel{ 0 };
  /** @brief pos as read on the step's own segment: just below pos for a forward step that ends on a segment end */
  double own_pos{ 0 };
};

/**
 * @brief The end of a step of constant acceleration that lasts step_time from start_pos at start_vel, forward along
 * the path or backward
 * @details A forward step that passes segment_end, or else reaches the end of path, ends there; a backward step that
 * reaches segment_end ends there. A backward step is not ended at the path's start
 * @param segment_end The first segment end past start_pos in the step's direction, null where there is none
 * @param path Read only for its length, and only by a forward step that does not pass segment_end
 */
inline StepEnd stepEnd(double start_pos,
                       double start_vel,
                       double acceleration,
                       double step_time,
                       bool forward,
                       const double* segment_end,
                       const Path& path)
{
  const double signed_time = forward ? step_time : -step_time;
  StepEnd end;
  end.whole_vel = start_vel + (signed_time * acceleration);
  end.whole_pos = start_pos + (signed_time * 0.5 * (start_vel + end.whole_vel));
  end.pos = end.whole_pos;
  end.vel = end.whole_vel;
  std::optional<double> clip_pos;
  if (segment_end != nullptr && (forward ? end.pos > *segment_end : end.pos <= *segment_end))
    clip_pos = *segment_end;
  else if (forward && end.pos >= path.getLength())
    clip_pos = path.getLength();
  if (clip_pos)
  {
    end.vel = start_vel + (*clip_pos - start_pos) * (end.whole_vel - start_vel) / (end.whole_pos - start_pos);
    end.pos = *clip_pos;
  }
  end.own_pos = forward && segment_end != nullptr && end.pos == *segment_end ? justBelow(end.pos) : end.pos;
  return end;
}

/**
 * @brief Narrow an admitted and an excluded value to neighbouring doubles and return the admitted one
 * @details A trial value is admitted where its margin is at least zero; the admitted value passed in is taken as
 * admitted whatever its margin. Trial values are taken by false position on the two margins; where a trial falls on
 * the side of the one before it, the margin of the end it leaves in place is halved (the Illinois method: Dowell and
 * Jarratt, "A modified regula falsi method for computing the root of an equation", BIT 11, 1971, Section 2). The
 * excluded value passed in counts as the trial before the first. A trial is the midpoint instead where a margin is not
 * finite, as that of an end not tried, where false position gives no value strictly between the two, and where the two
 * trials before it did not halve the distance between the two values: that distance therefore halves at least every
 * three trials, whatever the margins are. A value returned other than the admitted one passed in was tried and found
 * admitted
 */
template <typename Margin>
double
narrowToAdmitted(double admitted, double admitted_margin, double excluded, double excluded_margin, const Margin& margin)
{
  bool latest_admitted = false;
  double reference_distance = std::abs(excluded - admitted);
  int trials_since_reference = 0;
  while (true)
  {
    const double midpoint = 0.5 * (admitted + excluded);
    if (midpoint == admitted || midpoint == excluded)
      return admitted;

    double trial = midpoint;
    const bool halve = trials_since_reference == 2 && std::abs(excluded - admitted) > 0.5 * reference_distance;
    if (!halve && std::isfinite(admitted_margin) && std::isfinite(excluded_margin) && admitted_margin > excluded_margin)
    {
      const double false_position =
          admitted + ((excluded - admitted) * (admitted_margin / (admitted_margin - excluded_margin)));
      if ((admitted < false_position && false_position < excluded) ||
          (excluded < false_position && false_position < admitted))
        trial = false_position;
    }

    const double trial_margin = margin(trial);
    if (trial_margin >= 0.0)
    {
      if (latest_admitted)
        excluded_margin *= 0.5;
      admitted = trial;
      admitted_margin = trial_margin;
      latest_admitted = true;
    }
    else
    {
      if (!latest_admitted)
        admitted_margin *= 0.5;
      excluded = trial;
      excluded_margin = trial_margin;
      latest_admitted = false;
    }

    ++trials_since_reference;
    if (trials_since_reference == 3 || std::abs(excluded - admitted) <= 0.5 * reference_distance)
    {
      reference_distance = std::abs(excluded - admitted);
      trials_since_reference = 0;
    }
  }
}
}  // namespace

double
Trajectory::firstStepAcceleration(double path_pos, double path_vel, bool forward, const PathRead& start, double& margin)
{
  double start_min{ 0 };
  double start_max{ 0 };
  boundPathAcceleration(start.tangent, start.curvature, start.scale, path_vel, start_min, start_max);
  if (start_min > start_max)
  {
    margin = start_max - start_min;
    return std::numeric_limits<double>::quiet_NaN();
  }

  // The step's end is the one the pass takes: stepEnd over one time step to the next segment end in the step's
  // direction, read on the step's own segment
  const std::vector<double>& segment_ends = path_.getSegmentEnds();
  const double* segment_end = nullptr;
  if (forward)
  {
    const auto it = std::upper_bound(segment_ends.begin(), segment_ends.end(), path_pos);
    if (it != segment_ends.end())
      segment_end = &*it;
  }
  else
  {
    const auto it = std::lower_bound(segment_ends.begin(), segment_ends.end(), path_pos);
    if (it != segment_ends.begin())
      segment_end = &*std::prev(it);
  }
  double end_min{ 0 };
  double end_max{ 0 };
  bool before_path_start{ false };
  const auto read_end = [&](double acceleration) {
    const StepEnd end = stepEnd(path_pos, path_vel, acceleration, time_step_, forward, segment_end, path_);
    before_path_start = !forward && end.pos < 0.0;
    if (!before_path_start)
      getPathAccelerationBounds(end.own_pos, end.vel, end_min, end_max);
  };

  // A step runs in its pass's direction, as the path position increases with time (Kunz and Stilman 2012, Section V-B;
  // Pham and Pham 2018, Section II-A), so its end's velocity is at least zero. A step that turns back before its time
  // is over is excluded whatever the bounds at its end admit. to_rest is the acceleration that ends a step of the whole
  // time step at rest, one double nearer to zero where rounding leaves that end below rest. A step that a segment end
  // cuts short can stay above rest beyond to_rest; the search leaves those accelerations out
  const auto turns_back = [&](double acceleration) {
    return stepEnd(path_pos, path_vel, acceleration, time_step_, forward, segment_end, path_).vel < 0.0;
  };
  double to_rest = forward ? -path_vel / time_step_ : path_vel / time_step_;
  if (turns_back(to_rest))
    to_rest = std::nextafter(to_rest, 0.0);

  // The extreme is the pass's bound at the start: the maximum forward, the minimum backward. Where even that turns the
  // step back, every acceleration within the bounds at the start does. The opposite end of the search is the other
  // bound at the start, or to_rest where that bound turns the step back. The end admits an acceleration on a side where
  // it lies within the end's bound on that side, its margin there being how far within
  const double extreme = forward ? start_max : start_min;
  if (turns_back(extreme))
  {
    margin = forward ? extreme - to_rest : to_rest - extreme;
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double start_opposite = forward ? start_min : start_max;
  const double opposite = turns_back(start_opposite) ? to_rest : start_opposite;
  const auto admits_extreme = [&](double a) { return forward ? end_max >= a : end_min <= a; };
  const auto admits_opposite = [&](double a) { return forward ? end_min <= a : end_max >= a; };
  const auto extreme_margin = [&](double a) { return forward ? end_max - a : a - end_min; };
  const auto opposite_margin = [&](double a) { return forward ? a - end_min : end_max - a; };

  // To first order in the time step, the accelerations within the bounds at the end, taken where each leads, form an
  // interval: the end's maximum less the acceleration falls as the acceleration rises, and the acceleration less the
  // end's minimum rises. Near a vanishing tangent component, where the bounds change fast along the path, that can
  // fail. The pass's extreme within the bounds at the start is taken where the end admits it; otherwise the bound of
  // that interval on its side is searched for, to neighbouring doubles, between the extreme and the opposite end.
  // Whatever the search finds, an acceleration it returns was read at the step's end and lies within the bounds at both
  // of its ends. A backward step that ends before the path's start has no end to read: the least acceleration ends it
  // furthest back, so only the first trial can end there
  double acceleration = extreme;
  read_end(acceleration);
  if (before_path_start)
  {
    margin = std::numeric_limits<double>::infinity();
    return acceleration;
  }
  if (!admits_extreme(acceleration))
  {
    const double excluded_margin = extreme_margin(acceleration);
    read_end(opposite);
    margin = extreme_margin(opposite);
    if (!admits_extreme(opposite))
      return std::numeric_limits<double>::quiet_NaN();
    acceleration = narrowToAdmitted(opposite, margin, extreme, excluded_margin, [&](double trial) {
      read_end(trial);
      return extreme_margin(trial);
    });
    read_end(acceleration);
  }
  margin = opposite_margin(acceleration);
  return admits_opposite(acceleration) ? acceleration : std::numeric_limits<double>::quiet_NaN();
}

void Trajectory::leaveDiscontinuity(TrajectoryStep& switching_point,
                                    double& before_acceleration,
                                    double& after_acceleration)
{
  // A step's constant acceleration must lie within the bounds at both of its ends (Pham and Pham 2018, (22)). On the
  // limit curve the bounds at a discontinuity can admit a single acceleration, which the bounds at the end of a step
  // from there exclude at any step length; where a joint's tangent vanishes there, the joint drops out of the bounds
  // at the discontinuity and binds only along the step. The switching velocity is lowered, to neighbouring doubles,
  // towards the highest from which both the backward and the forward step admit one. The search takes the admitted
  // velocities to run from rest up to that one: for a step of fixed path length the constraints at both of its ends
  // are convex in the squared velocity and the acceleration, so the admitted velocities form an interval (Pham and
  // Pham 2018, Section III-A, (22)), and under kinematic limits rest lies in it; for a step of fixed time, whose end
  // moves with the velocity and the acceleration, that holds to first order. Whatever the premise, a velocity the
  // search returns above rest was tried and admits both first steps. Both are steps of the full time step: (22)
  // constrains a node over the grid interval next to it, and the interval the passes integrate at is the time step. A
  // shorter first step can admit a higher velocity, but neither paper gives its length. The velocity found therefore
  // depends on the time step
  const double path_pos = switching_point.path_pos_;

  // The bounds at the start of a first step change with the velocity only, so the path is read there once: on the
  // side the step lies on, below the segment end for the backward step
  const auto read_start = [&](double start_pos) {
    PathRead start;
    start.scale = readPath(start_pos, true);
    start.tangent = tangent_buffer_;
    start.curvature = curvature_buffer_;
    return start;
  };
  const PathRead backward_start = read_start(justBelow(path_pos));
  const PathRead forward_start = read_start(path_pos);

  // A velocity's margin is the backward step's where that step admits no acceleration, else the forward step's
  // where that one admits none, else the lesser of the two. The accelerations of the first steps it evaluated are
  // left in before_acceleration and after_acceleration, the forward one only where the backward step admits one
  const auto margin_at = [&](double path_vel) {
    double before_margin{ 0 };
    double after_margin{ 0 };
    before_acceleration = firstStepAcceleration(path_pos, path_vel, false, backward_start, before_margin);
    if (std::isnan(before_acceleration))
      return before_margin;
    after_acceleration = firstStepAcceleration(path_pos, path_vel, true, forward_start, after_margin);
    return std::isnan(after_acceleration) ? after_margin : std::min(before_margin, after_margin);
  };
  const auto admits_none = [&] { return std::isnan(before_acceleration) || std::isnan(after_acceleration); };

  const double margin = margin_at(switching_point.path_vel_);
  if (admits_none())
  {
    // Rest is not tried before the search, so it starts without a margin there
    switching_point.path_vel_ =
        narrowToAdmitted(0.0, std::numeric_limits<double>::quiet_NaN(), switching_point.path_vel_, margin, margin_at);
    margin_at(switching_point.path_vel_);
    // Where not even rest admits both first steps, the passes leave from rest at the bounds read there on each side
    if (admits_none())
    {
      before_acceleration = getMinMaxPathAcceleration(justBelow(path_pos), switching_point.path_vel_, false);
      after_acceleration = getMinMaxPathAcceleration(path_pos, switching_point.path_vel_, true);
    }
  }
}

bool Trajectory::getNextVelocitySwitchingPoint(double path_pos,
                                               bool resume_at_step_down,
                                               TrajectoryStep& next_switching_point,
                                               double& before_acceleration,
                                               double& after_acceleration)
{
  const double step_size = 0.001;
  const double accuracy = 0.000001;
  const double start_path_pos = path_pos;

  // Start the scan one step past path_pos, so the switching point it brackets lies past path_pos and a search that
  // resumes from it advances. Where the two slopes agree to rounding, as under very high velocity limits, path_pos
  // itself could otherwise stop the scan and bracket a switching point behind it.
  // Resuming just short of a step down on which the forward pass stopped, whether the scan starts on a sink is read
  // past the step, so that a sink there shorter than a scan step is not passed. At a limit step this is bit for bit
  // the read the acceleration search's rule makes on that side; at a segment end that is no limit step, where the
  // acceleration curve steps down, the acceleration search tests the end by (38) on the acceleration curve, and this
  // read only decides where the velocity scan starts
  const double ahead = std::nextafter(path_pos, std::numeric_limits<double>::infinity());
  bool start = resume_at_step_down ? getMinMaxPhaseSlope(ahead + EPS, getVelocityMaxPathVelocity(ahead), false) >=
                                         getVelocityMaxPathVelocityDeriv(ahead + (2.0 * EPS)) :
                                     getMinMaxPhaseSlope(path_pos, getVelocityMaxPathVelocity(path_pos), false) >=
                                         getVelocityMaxPathVelocityDeriv(path_pos);
  // Whether the scan stops at s: the curve was a sink at or before s, and at s it is a source or singular
  const auto stops = [&](double s) {
    const double phase_slope = getMinMaxPhaseSlope(s, getVelocityMaxPathVelocity(s), false);
    const double curve_slope = getVelocityMaxPathVelocityDeriv(s);
    if (phase_slope >= curve_slope)
      start = true;
    return start && !(phase_slope > curve_slope);
  };

  // A scan step that would cross a velocity limit step, where the velocity limit curve jumps, first samples that
  // curve's left limit there, and no bracket spans the jump: (40) is a zero of a function continuous only between such
  // steps, and the acceleration search's rule decides the step itself. A scan that goes on past a step brackets from
  // the step on; a scan that starts on a step's left limit goes on from the step
  double grid_pos = path_pos;
  double before_path_pos{ NAN };
  double after_path_pos{ NAN };
  bool stopped{ false };
  while (!stopped)
  {
    const double next_grid_pos = grid_pos + step_size;
    double lower_path_pos = grid_pos;
    bool past_limit_step{ false };
    for (double limit_step = path_.getNextVelocityLimitStep(grid_pos); !stopped && limit_step <= next_grid_pos;
         limit_step = path_.getNextVelocityLimitStep(limit_step))
    {
      const double left_limit = justBelow(limit_step);
      if (lower_path_pos < left_limit && stops(left_limit))
      {
        stopped = true;
        before_path_pos = lower_path_pos;
        after_path_pos = left_limit;
      }
      else
      {
        lower_path_pos = limit_step;
        past_limit_step = true;
      }
    }
    if (stopped)
      break;

    grid_pos = next_grid_pos;
    stopped = stops(grid_pos);
    if (grid_pos >= path_.getLength())
    {
      return true;  // end of trajectory reached
    }
    before_path_pos = past_limit_step ? lower_path_pos : grid_pos - step_size;
    after_path_pos = grid_pos;
  }

  while (after_path_pos - before_path_pos > accuracy)
  {
    path_pos = (before_path_pos + after_path_pos) / 2.0;
    if (getMinMaxPhaseSlope(path_pos, getVelocityMaxPathVelocity(path_pos), false) >
        getVelocityMaxPathVelocityDeriv(path_pos))
    {
      before_path_pos = path_pos;
    }
    else
    {
      after_path_pos = path_pos;
    }
  }

  // The minimum path acceleration on the velocity limit curve jumps where the curvature does, at a segment end, and the
  // scan for (40) brackets such a jump as it would a zero. A segment end in the bracket is the switching point, by
  // (41)-(42) (Kunz and Stilman 2012, Section VII-B.2), or lies within the search's accuracy of a zero of (40). Only a
  // segment end past the search's start counts, so a search that resumes from it advances. A lookup at the segment end
  // reads the segment after it, so the accelerations are read EPS inside each side. As a backstop, the velocity limit
  // steps in the bracket are skipped: the scan brackets no velocity limit step, except where a step lies exactly on a
  // previous grid sample and grid_pos - step_size rounds one ulp below it; then the search must not return the step,
  // which the acceleration search's rule for the combined limit curve owns
  const std::vector<double>& segment_ends = path_.getSegmentEnds();
  auto segment_end =
      std::upper_bound(segment_ends.begin(), segment_ends.end(), std::max(start_path_pos, before_path_pos));
  while (segment_end != segment_ends.end() && *segment_end <= after_path_pos && path_.isVelocityLimitStep(*segment_end))
    ++segment_end;
  if (segment_end != segment_ends.end() && *segment_end <= after_path_pos)
  {
    const double switching_path_pos = *segment_end;
    const double switching_path_vel = getVelocityMaxPathVelocity(switching_path_pos);
    before_acceleration = getMinMaxPathAcceleration(switching_path_pos - EPS, switching_path_vel, false);
    after_acceleration = getMinMaxPathAcceleration(switching_path_pos + EPS, switching_path_vel, true);
    next_switching_point = TrajectoryStep(switching_path_pos, switching_path_vel);
    return false;
  }

  before_acceleration = getMinMaxPathAcceleration(before_path_pos, getVelocityMaxPathVelocity(before_path_pos), false);
  after_acceleration = getMinMaxPathAcceleration(after_path_pos, getVelocityMaxPathVelocity(after_path_pos), true);
  next_switching_point = TrajectoryStep(after_path_pos, getVelocityMaxPathVelocity(after_path_pos));
  return false;
}

// Returns true if end of path is reached
bool Trajectory::integrateForward(std::list<TrajectoryStep>& trajectory,
                                  double acceleration,
                                  bool& stopped_at_step_down,
                                  bool from_zero_tangent)
{
  stopped_at_step_down = false;
  double path_pos = trajectory.back().path_pos_;
  double path_vel = trajectory.back().path_vel_;

  const std::list<std::pair<double, bool>>& switching_points = path_.getSwitchingPoints();
  auto next_discontinuity = switching_points.begin();

  while (true)
  {
    while ((next_discontinuity != switching_points.end()) &&
           (next_discontinuity->first <= path_pos || !next_discontinuity->second))
    {
      ++next_discontinuity;
    }

    const double old_path_pos = path_pos;
    const double old_path_vel = path_vel;

    // Every step that crosses a discontinuity ends on it, so none goes on with the acceleration of the segment before,
    // and none ends just past it, which would add an almost identical step in the next run
    // (https://github.com/ros-planning/moveit/issues/1665). The step that crosses the end of the path ends there.
    // own_pos is the step's end as read on the step's own segment: just below a segment end the step ends on
    const double* segment_end = next_discontinuity != switching_points.end() ? &next_discontinuity->first : nullptr;
    double own_pos{ 0 };
    const auto take_step = [&](double step_acceleration, double step_time) {
      const StepEnd end = stepEnd(old_path_pos, old_path_vel, step_acceleration, step_time, true, segment_end, path_);
      path_pos = end.pos;
      path_vel = end.vel;
      own_pos = end.own_pos;
    };
    double step_time = time_step_;
    take_step(acceleration, step_time);

    // The step's constant acceleration, the maximum at its start, must lie within the bounds at its end too (Kunz and
    // Stilman 2012, (21)-(23); Pham and Pham 2018, (22)). The end is read on the step's own segment
    double end_pos{ 0 };
    double end_vel{ 0 };
    double end_acceleration{ 0 };
    double end_min_acceleration{ 0 };
    const auto read_end = [&] {
      end_pos = own_pos;
      end_vel = path_vel;
      getPathAccelerationBounds(end_pos, end_vel, end_min_acceleration, end_acceleration);
    };
    read_end();

    // Where the bounds at the end admit accelerations, but none that the bounds at the start admit too, no constant
    // acceleration satisfies both, and the step's time is halved until they share one, or until the end lies above the
    // acceleration limit curve. Within a segment the bounds are continuous below the acceleration limit curve, and on
    // it except where a joint's tangent vanishes. Where they are continuous and the bounds at the start admit an
    // interval of accelerations, the ends of a short enough step share one, so there the halving goes on until the
    // step no longer leaves its start only where the bounds at the start admit a single acceleration, on the
    // acceleration limit curve, or none. The step is then taken at the full time step, which guarantees nothing beyond
    // an unhalved step: its acceleration is not known to lie within the bounds at both of its ends
    const auto ends_share_no_acceleration = [&] {
      if (end_min_acceleration > end_acceleration)
        return false;
      if (end_min_acceleration > acceleration)
        return true;
      if (end_acceleration >= acceleration)
        return false;
      return end_acceleration < getMinMaxPathAcceleration(old_path_pos, old_path_vel, false);
    };
    // The pass's first step from a switching point where a joint's tangent vanishes (Kunz and Stilman 2012, (39))
    // starts at it and is not halved. On the limit curve the bounds are not continuous there: they admit an interval of
    // accelerations at the point and a single one next to it (Section VII-A.2), as the joint whose tangent vanishes
    // drops out of the bounds only at the point. The halving's premise, bounds continuous along the step, fails: a
    // shorter step's end bounds do not approach the start's, and very close to the point they are the quotient of two
    // numbers of rounding size
    while (!from_zero_tangent && ends_share_no_acceleration())
    {
      step_time *= 0.5;
      take_step(acceleration, step_time);
      if (path_pos == old_path_pos)
      {
        step_time = time_step_;
        take_step(acceleration, step_time);
        read_end();
        break;
      }
      read_end();
    }
    from_zero_tangent = false;

    // Where the maximum at the end is the lower, the step is taken again at it, in the same time. Where the bounds
    // there admit no acceleration ((24) fails: above the acceleration limit curve, Section VII), the step is kept and
    // left to the hit check below, which reads the acceleration curve on the step's own segment
    if (end_acceleration < acceleration && end_min_acceleration <= end_acceleration)
    {
      acceleration = end_acceleration;
      take_step(acceleration, step_time);
    }

    // A step clipped onto a limit step lies on the segment before it, whose limits it keeps, while the limit step's
    // position reads the segment after it
    const bool on_segment_end = segment_end != nullptr && path_pos == *segment_end;
    const bool on_limit_step = on_segment_end && path_.isLimitStep(path_pos);
    const double limit_pos = on_limit_step ? justBelow(path_pos) : path_pos;

    // The step that reaches the end ends on it, within the limits there, so the backward pass from the end joins a step
    // that keeps them, also where the path ends moving
    if (path_pos >= path_.getLength())
    {
      path_vel = std::min({ path_vel, getVelocityMaxPathVelocity(path_pos), getAccelerationMaxPathVelocity(path_pos) });
      trajectory.emplace_back(path_pos, path_vel);
      return true;
    }

    if (path_vel < 0.0)
    {
      valid_ = false;
      TESSERACT_LOG_ERROR("Error while integrating forward: Negative path velocity");
      return true;
    }

    // The clamp and the hit check read the limits of the segment the step lies on
    if (path_vel > getVelocityMaxPathVelocity(limit_pos) &&
        getMinMaxPhaseSlope(old_path_pos, getVelocityMaxPathVelocity(old_path_pos), false) <=
            getVelocityMaxPathVelocityDeriv(old_path_pos))
    {
      // The step's clamp onto the velocity limit curve is taken only where the acceleration that tracks the curve over
      // the step, the constant one that reaches it at the step's end, is feasible at the step's start; the clamp lowers
      // the step's end, so that acceleration only needs to reach the minimum. Otherwise the curve turned into a sink
      // within the step (Kunz and Stilman 2012, Section VI, step 3): the step keeps the acceleration bound, and the
      // pass leaves the curve where the step crosses it, through the hit check below (Section VIII-A, then step 4), or
      // at a limit step through the stop there
      const double curve_vel = getVelocityMaxPathVelocity(limit_pos);
      const double curve_acceleration =
          ((curve_vel * curve_vel) - (old_path_vel * old_path_vel)) / (2.0 * (path_pos - old_path_pos));
      if (curve_acceleration >= getMinMaxPathAcceleration(old_path_pos, old_path_vel, false))
        path_vel = curve_vel;
    }

    trajectory.emplace_back(path_pos, path_vel);

    // After the clamp, a step still above the limit after a step down ends the forward pass, which keeps the step, so
    // that the forward pass reaches the limit step and a backward pass from there or later meets it below that step.
    // So does a step that ends on a join within the limit curve before it, on or below the velocity curve the clamp
    // reads and the acceleration curve of its own segment, but above the acceleration curve after it: the pass is above
    // the curve at the join (Kunz and Stilman 2012, Section VI, step 2), which the hit check, reading the step's own
    // segment, does not see, and the search for the next switching point starts just short of the join. A step that
    // ends there above the velocity curve, whose clamp was refused, is left to the hit check
    if ((on_limit_step && path_vel > getMaxPathVelocity(path_pos)) ||
        (on_segment_end && !on_limit_step && path_vel > getAccelerationMaxPathVelocity(path_pos) &&
         path_vel <= getAccelerationMaxPathVelocity(own_pos) && path_vel <= getVelocityMaxPathVelocity(limit_pos)))
    {
      stopped_at_step_down = true;
      return false;
    }

    // The next step's maximum is the one read at this step's end, where the end still lies where it was read
    acceleration = path_pos == end_pos && path_vel == end_vel ? end_acceleration :
                                                                getMinMaxPathAcceleration(path_pos, path_vel, true);

    // At rest with no acceleration the position never changes and nothing else ends the loop
    if (path_vel == 0 && acceleration == 0)
    {
      valid_ = false;
      TESSERACT_LOG_ERROR("Error while integrating forward: zero path velocity and acceleration, a moving joint "
                          "likely has a zero acceleration limit");
      return true;
    }

    if (path_vel > getAccelerationMaxPathVelocity(own_pos) || path_vel > getVelocityMaxPathVelocity(limit_pos))
    {
      // Find more accurate intersection with max-velocity curve using bisection
      TrajectoryStep overshoot = trajectory.back();
      trajectory.pop_back();
      const double stored_path_pos = trajectory.back().path_pos_;
      double before = stored_path_pos;
      double before_path_vel = trajectory.back().path_vel_;
      double after = overshoot.path_pos_;
      double after_path_vel = overshoot.path_vel_;
      while (after - before > EPS)
      {
        const double midpoint = 0.5 * (before + after);
        double midpoint_path_vel = 0.5 * (before_path_vel + after_path_vel);

        if (midpoint_path_vel > getVelocityMaxPathVelocity(midpoint) &&
            getMinMaxPhaseSlope(before, getVelocityMaxPathVelocity(before), false) <=
                getVelocityMaxPathVelocityDeriv(before))
        {
          midpoint_path_vel = getVelocityMaxPathVelocity(midpoint);
        }

        if (midpoint_path_vel > getAccelerationMaxPathVelocity(midpoint) ||
            midpoint_path_vel > getVelocityMaxPathVelocity(midpoint))
        {
          after = midpoint;
          after_path_vel = midpoint_path_vel;
        }
        else
        {
          before = midpoint;
          before_path_vel = midpoint_path_vel;
        }
      }
      // Whether the bisection moved off the step before the overshoot
      const bool moved = before > stored_path_pos;
      // A bisection that did not move stores nothing: storing the step before the overshoot again would end the
      // trajectory on a step of zero length, which has no slope for the backward pass to meet. Only where the
      // trajectory holds just its start, as when the first step overshoots, is the start stored again, as the backward
      // pass needs two steps. From a moving start that step takes no time; from rest the trajectory then ends invalid
      if (moved || trajectory.size() == 1)
        trajectory.emplace_back(before, before_path_vel);

      // Nothing in this step is read past the segment it lies on: the curve the bisection crossed is read no further
      // than own_pos either
      const double curve_pos = std::min(after, own_pos);
      if (getAccelerationMaxPathVelocity(curve_pos) < getVelocityMaxPathVelocity(curve_pos))
      {
        // Steps that cross a discontinuity end on it, so reaching it counts as passing it. Past the last discontinuity
        // only the end of the path follows, which after cannot pass
        if (next_discontinuity != switching_points.end() && after >= next_discontinuity->first)
        {
          return false;
        }

        if (getMinMaxPhaseSlope(trajectory.back().path_pos_, trajectory.back().path_vel_, true) >
            getAccelerationMaxPathVelocityDeriv(trajectory.back().path_pos_))
        {
          return false;
        }
      }
      else
      {
        if (getMinMaxPhaseSlope(trajectory.back().path_pos_, trajectory.back().path_vel_, false) >
            getVelocityMaxPathVelocityDeriv(trajectory.back().path_pos_))
        {
          return false;
        }
      }

      // The limit curve was hit where it is a trajectory source, so the pass goes on (Kunz and Stilman 2012, Section
      // VIII-A). It goes on from the point the bisection stored, at the maximum acceleration there, so the next step
      // starts where the stored trajectory ends; the overshoot lies past the limit curve. After a bisection that did
      // not move, going on from the step before the overshoot could repeat the same step, overshoot and bisection
      // without end. The pass then goes on from the overshoot, so every continuation advances: by more than half the
      // bisection's accuracy, or by the step taken, which leaves its start
      if (moved)
      {
        path_pos = before;
        path_vel = before_path_vel;
        acceleration = getMinMaxPathAcceleration(path_pos, path_vel, true);
      }
    }
  }
}

void Trajectory::integrateBackward(std::list<TrajectoryStep>& start_trajectory,
                                   double path_pos,
                                   double path_vel,
                                   double acceleration,
                                   bool from_zero_tangent)
{
  auto start2 = start_trajectory.end();
  --start2;
  auto start1 = start2;
  --start1;
  std::list<TrajectoryStep> trajectory;
  double slope{ 0 };
  assert(start1->path_pos_ < path_pos ||
         tesseract::common::almostEqualRelativeAndAbs(start1->path_pos_, path_pos, EPS));

  // The segment ends, from the last one before path_pos down
  const std::list<std::pair<double, bool>>& switching_points = path_.getSwitchingPoints();
  auto prev_discontinuity = switching_points.rbegin();

  // The velocity limit curve at the last backward step's lower end, set by that step and read only by the crossing
  // test before the next step, ahead of the one other move of path_pos: going on from a crossing
  double max_path_vel{ 0 };

  while (start1 != start_trajectory.begin() || path_pos >= 0.0)
  {
    // Take a backward step while the forward step starts below the backward one's lower end, else go to the forward
    // step before. Strict, so that no overlapping pair of steps is skipped. The first step is taken regardless, as the
    // pass may start up to EPS below the forward step's start and the meeting test needs a backward step, and so is
    // every step once the forward steps run out
    if (trajectory.empty() || start1->path_pos_ < path_pos || start1 == start_trajectory.begin())
    {
      // The step before met no forward step. Integrated exactly, a backward pass reaches the limit curve only at a
      // source, where a switching point was missed and the algorithm fails (Kunz and Stilman 2012, Section VI, step 5),
      // or where the velocity limit curve is singular and the pass follows it (see below). It crosses a sink only by
      // integration error, as the forward pass crosses a source (Section VIII-A), and goes on. The crossing is found by
      // bisection on the step, to the forward pass's accuracy. It is a source where the maximum acceleration leads
      // below the curve or, on the acceleration limit curve, along it, as in the forward pass's test there
      if (!trajectory.empty() && (path_vel > max_path_vel || path_vel > getAccelerationMaxPathVelocity(path_pos)))
      {
        double above_pos = path_pos;
        double above_vel = path_vel;
        double below_pos = trajectory.front().path_pos_;
        double below_vel = trajectory.front().path_vel_;
        while (below_pos - above_pos > EPS)
        {
          const double midpoint = 0.5 * (above_pos + below_pos);
          const double midpoint_vel = 0.5 * (above_vel + below_vel);
          if (midpoint_vel > getAccelerationMaxPathVelocity(midpoint) ||
              midpoint_vel > getVelocityMaxPathVelocity(midpoint))
          {
            above_pos = midpoint;
            above_vel = midpoint_vel;
          }
          else
          {
            below_pos = midpoint;
            below_vel = midpoint_vel;
          }
        }
        const double below_slope = getMinMaxPhaseSlope(below_pos, below_vel, true);
        const bool source = getAccelerationMaxPathVelocity(above_pos) < getVelocityMaxPathVelocity(above_pos) ?
                                below_slope <= getAccelerationMaxPathVelocityDeriv(below_pos) :
                                below_slope < getVelocityMaxPathVelocityDeriv(below_pos);
        if (source)
        {
          valid_ = false;
          TESSERACT_LOG_ERROR("Error while integrating backward: hit the limit curve");
          end_trajectory_ = trajectory;
          return;
        }

        // Above the limit curve no acceleration is feasible (Section VII), so the minimum acceleration read at the
        // step's end is meaningless there. The pass goes on from the crossing the bisection found, on or under the
        // curve, at the minimum acceleration there, as the forward pass goes on from its bisection's point (Section
        // VIII-A); the step's part above the curve is dropped. The crossing lies strictly inside the step, so it reads
        // the step's own segment. A bisection that did not move leaves the crossing at the step's upper end, from where
        // the pass would repeat the step, or read the segment above it: the pass then goes on from the step's end
        if (below_pos < trajectory.front().path_pos_)
        {
          path_pos = below_pos;
          path_vel = below_vel;
          acceleration = getMinMaxPathAcceleration(path_pos, path_vel, false);

          // The meeting test walks the forward steps down only, so each backward step starts at the forward step that
          // holds its upper end: start1 < path_pos <= start2, unless start2 is the last or start1 the first. Raising
          // path_pos moves that pair up with it, so no forward step between the step's old lower end and the crossing
          // escapes the test
          while (std::next(start2) != start_trajectory.end() && start2->path_pos_ < path_pos)
          {
            ++start1;
            ++start2;
          }
        }
      }

      trajectory.emplace_front(path_pos, path_vel);
      const double old_path_pos = path_pos;
      const double old_path_vel = path_vel;

      // A step must not cross a segment end, where the curvature, and with it the feasible acceleration, jumps: end it
      // there, as integrateForward does, and take the next step's acceleration from the segment it lies in
      while (prev_discontinuity != switching_points.rend() &&
             (prev_discontinuity->first >= old_path_pos || !prev_discontinuity->second))
        ++prev_discontinuity;
      const double* segment_end = prev_discontinuity != switching_points.rend() ? &prev_discontinuity->first : nullptr;
      const auto take_step = [&](double step_acceleration, double step_time) {
        const StepEnd end =
            stepEnd(old_path_pos, old_path_vel, step_acceleration, step_time, false, segment_end, path_);
        path_pos = end.pos;
        path_vel = end.vel;
        // Taken from the step before it is clipped, which lies on the same line as the clipped one and is not shorter.
        // A halved step gives it only to the accuracy its own length allows
        slope = (old_path_vel - end.whole_vel) / (old_path_pos - end.whole_pos);
      };
      double step_time = time_step_;
      take_step(acceleration, step_time);
      // As in integrateForward, the pass's first step, the one taken while the trajectory holds only the pass's start,
      // is not halved from a switching point where a joint's tangent vanishes: on the limit curve the bounds are not
      // continuous there, so a shorter step does not bring its ends' bounds together
      const bool first_from_zero_tangent = from_zero_tangent && trajectory.size() == 1;

      // The step's constant acceleration, the minimum at its upper end, must lie within the bounds at its lower end too
      // (Kunz and Stilman 2012, (21)-(23); Pham and Pham 2018, (22)). A lower end on a segment end reads the segment
      // that starts there, the step's own. It is read only on the path, and off it end_pos equals no position
      double end_pos{ NAN };
      double end_vel{ NAN };
      double end_acceleration{ NAN };
      if (path_pos >= 0.0)
      {
        double end_max_acceleration{ 0 };
        const auto read_end = [&] {
          end_pos = path_pos;
          end_vel = path_vel;
          double end_min_acceleration{ 0 };
          getPathAccelerationBounds(end_pos, end_vel, end_min_acceleration, end_max_acceleration);
          end_acceleration = end_min_acceleration;
        };
        read_end();

        // Where the bounds at the lower end admit accelerations, but none that the bounds at the upper end admit too,
        // the step's time is halved as in integrateForward. The upper end is read on the step's own segment, below a
        // segment end it lies on
        const auto ends_share_no_acceleration = [&] {
          if (end_acceleration > end_max_acceleration)
            return false;
          if (end_max_acceleration < acceleration)
            return true;
          if (end_acceleration <= acceleration)
            return false;
          const std::vector<double>& segment_ends = path_.getSegmentEnds();
          const double start_pos = std::binary_search(segment_ends.begin(), segment_ends.end(), old_path_pos) ?
                                       justBelow(old_path_pos) :
                                       old_path_pos;
          return end_acceleration > getMinMaxPathAcceleration(start_pos, old_path_vel, true);
        };
        while (!first_from_zero_tangent && ends_share_no_acceleration())
        {
          step_time *= 0.5;
          take_step(acceleration, step_time);
          if (path_pos == old_path_pos)
          {
            step_time = time_step_;
            take_step(acceleration, step_time);
            read_end();
            break;
          }
          read_end();
        }

        // Where the minimum at the lower end is the higher, the step is taken again at it, in the same time. Where the
        // bounds there admit no acceleration ((24) fails: above the acceleration limit curve, Section VII), the step is
        // kept and left to the crossing test before the next step
        if (end_acceleration > acceleration && end_acceleration <= end_max_acceleration)
        {
          acceleration = end_acceleration;
          take_step(acceleration, step_time);
        }
      }

      // A step that lands on the segment end takes the next acceleration below it too
      const double acceleration_pos =
          segment_end != nullptr && path_pos == *segment_end ? justBelow(path_pos) : path_pos;
      // The next step's minimum is the one read at this step's lower end, where that end still lies where it was read
      acceleration = acceleration_pos == end_pos && path_vel == end_vel ?
                         end_acceleration :
                         getMinMaxPathAcceleration(acceleration_pos, path_vel, false);

      // A pass that runs into the velocity limit curve where the curve can be followed has passed a velocity switching
      // point the search stepped over (Kunz and Stilman 2012, Section VIII-B). The time-optimal trajectory follows the
      // curve back to that switching point, as the forward pass follows it (Section VI, step 3), and leaves it there,
      // where the minimum acceleration takes the pass below the curve
      max_path_vel = getVelocityMaxPathVelocity(path_pos);
      if (path_vel > max_path_vel &&
          getMinMaxPhaseSlope(path_pos, max_path_vel, false) <= getVelocityMaxPathVelocityDeriv(path_pos) &&
          getMinMaxPhaseSlope(path_pos, max_path_vel, true) >= getVelocityMaxPathVelocityDeriv(path_pos))
      {
        path_vel = max_path_vel;
        slope = (old_path_vel - path_vel) / (old_path_pos - path_pos);
        acceleration = getMinMaxPathAcceleration(acceleration_pos, path_vel, false);
      }

      // At rest with no deceleration the position never changes and nothing else ends the loop
      if (path_vel == 0 && acceleration == 0)
      {
        valid_ = false;
        TESSERACT_LOG_ERROR("Error while integrating backward: zero path velocity and acceleration");
        end_trajectory_ = trajectory;
        return;
      }

      if (path_vel < 0.0)
      {
        valid_ = false;
        TESSERACT_LOG_ERROR("Error while integrating backward: Negative path velocity");
        end_trajectory_ = trajectory;
        return;
      }
    }
    else
    {
      --start1;
      --start2;
    }

    // Check for intersection between current start trajectory and backward
    // trajectory segments
    const double start_slope = (start2->path_vel_ - start1->path_vel_) / (start2->path_pos_ - start1->path_pos_);

    // Parallel lines meet only where they coincide, to within EPS, and are joined at the forward step's midpoint: the
    // part of the forward step before the join takes up their difference, and at half a step or more it does so with a
    // negligible acceleration. An overlap that misses the midpoint leaves the join to a later pair of steps. Parallel
    // lines further apart are left with a NaN intersection, which no position test below accepts; only the comparison
    // at the overlap's ends can still join them
    double intersection_path_pos = std::numeric_limits<double>::quiet_NaN();
    bool coincident{ false };
    if (!tesseract::common::almostEqualRelativeAndAbs(slope, start_slope, EPS))
    {
      intersection_path_pos =
          (start1->path_vel_ - path_vel + slope * path_pos - start_slope * start1->path_pos_) / (slope - start_slope);
    }
    else if (tesseract::common::almostEqualRelativeAndAbs(
                 start1->path_vel_ + (start_slope * (path_pos - start1->path_pos_)), path_vel, EPS))
    {
      coincident = true;
      intersection_path_pos = start1->path_pos_ + (start2->path_pos_ - start1->path_pos_) / 2.0;
    }

    // The meeting point must lie on both steps
    const double pos_max = std::max(start1->path_pos_, path_pos);
    const double pos_min = std::min(start2->path_pos_, trajectory.front().path_pos_);
    bool meets = pos_max <= intersection_path_pos && intersection_path_pos <= pos_min;

    // The forward pass ends up to EPS short of where it meets the limit curve, as its bisection stops there, so past
    // its last step the backward step may meet the forward one's line within EPS. The meeting point must still lie on
    // the backward step, or past the start of the pass, which the join then takes. The forward step's line holds only
    // in the segment the step lies in, as the feasible acceleration jumps at a segment end
    const std::vector<double>& segment_ends = path_.getSegmentEnds();
    const auto ends_segment_between = [&segment_ends](double from, double to) {
      const auto segment_end = std::lower_bound(segment_ends.begin(), segment_ends.end(), from);
      return segment_end != segment_ends.end() && *segment_end < to;
    };
    if (!coincident && std::next(start2) == start_trajectory.end() && start2->path_pos_ < intersection_path_pos &&
        intersection_path_pos <= start2->path_pos_ + EPS && path_pos <= intersection_path_pos &&
        (intersection_path_pos <= trajectory.front().path_pos_ || trajectory.size() == 1) &&
        !ends_segment_between(start2->path_pos_, std::min(intersection_path_pos, trajectory.front().path_pos_)))
      meets = true;

    // Lines that cross on the overlap of the steps can round their meeting point just outside it. Then read each step
    // at the overlap's ends, exactly at its own ends, so that two pairs of steps sharing an end agree on which side of
    // the forward step the backward one passes, and join where the difference vanishes
    if (!meets && !coincident && pos_max <= pos_min)
    {
      const auto on = [](double pos0, double vel0, double pos1, double vel1, double pos) {
        if (pos == pos0)
          return vel0;
        if (pos == pos1)
          return vel1;
        return vel0 + ((vel1 - vel0) * (pos - pos0) / (pos1 - pos0));
      };
      const auto difference = [&](double pos) {
        return on(path_pos, path_vel, trajectory.front().path_pos_, trajectory.front().path_vel_, pos) -
               on(start1->path_pos_, start1->path_vel_, start2->path_pos_, start2->path_vel_, pos);
      };
      const double low = difference(pos_max);
      const double high = difference(pos_min);
      if ((low >= 0.0 && high <= 0.0) || (low <= 0.0 && high >= 0.0))
      {
        meets = true;
        intersection_path_pos = (low == high) ?
                                    pos_min :
                                    std::clamp(pos_max + ((pos_min - pos_max) * low / (low - high)), pos_max, pos_min);
      }
    }

    if (meets)
    {
      // Coincident lines can still lie up to EPS apart, so join them on the backward line, which the next step follows
      const double intersection_path_vel =
          coincident ? path_vel + (slope * (intersection_path_pos - path_pos)) :
                       start1->path_vel_ + (start_slope * (intersection_path_pos - start1->path_pos_));

      // Join the two at the meeting point, dropping forward steps the backward pass already starts below, so that
      // positions, and the times computed from them, never go back. A meeting point past the backward pass's start,
      // which the forward pass's end allows, or within a negligible fraction of the gap from either neighbour, joins at
      // that neighbour instead, so no step lasts only a rounding error
      start_trajectory.erase(start2, start_trajectory.end());
      while (start_trajectory.size() > 1 && !(start_trajectory.back().path_pos_ < trajectory.front().path_pos_))
        start_trajectory.pop_back();
      const double gap = trajectory.front().path_pos_ - start_trajectory.back().path_pos_;
      constexpr double negligible = 1e-12;
      if (intersection_path_pos - start_trajectory.back().path_pos_ > negligible * gap &&
          trajectory.front().path_pos_ - intersection_path_pos > negligible * gap)
        start_trajectory.emplace_back(intersection_path_pos, intersection_path_vel);
      start_trajectory.splice(start_trajectory.end(), trajectory);
      return;
    }
  }

  valid_ = false;
  // Arriving at the path's start below the start velocity, the pass shows that no braking from it meets the limit the
  // pass starts at
  const char* cause = "";
  if (path_vel < start_trajectory.front().path_vel_)
    cause = "; the path leaves no room to slow down from the start velocity";
  TESSERACT_LOG_ERROR("Error while integrating backward: Did not hit start trajectory{}", cause);
  end_trajectory_ = trajectory;
}

void Trajectory::getPathAccelerationBounds(double path_position,
                                           double path_velocity,
                                           double& min_acceleration,
                                           double& max_acceleration) const
{
  const LimitScale scale = readPath(path_position, true);
  boundPathAcceleration(tangent_buffer_, curvature_buffer_, scale, path_velocity, min_acceleration, max_acceleration);
}

void Trajectory::boundPathAcceleration(const Eigen::VectorXd& tangent,
                                       const Eigen::VectorXd& curvature,
                                       const LimitScale& scale,
                                       double path_velocity,
                                       double& min_acceleration,
                                       double& max_acceleration) const
{
  double upper = std::numeric_limits<double>::max();
  double lower = std::numeric_limits<double>::max();
  for (unsigned int i = 0; i < joint_num_; ++i)
  {
    // !almostEqualRelativeAndAbs(c, 0.0, eps) for the finite c a tangent has
    if (std::abs(tangent[i]) > std::numeric_limits<double>::epsilon())
    {
      const double limit = (max_acceleration_[i] * scale.acceleration) / std::abs(tangent[i]);
      const double centripetal = curvature[i] * path_velocity * path_velocity / tangent[i];
      upper = std::min(upper, limit - centripetal);
      lower = std::min(lower, limit + centripetal);
    }
  }
  min_acceleration = -lower;
  max_acceleration = upper;
}

double Trajectory::getMinMaxPathAcceleration(double path_position, double path_velocity, bool max)
{
  double min_acceleration{ 0 };
  double max_acceleration{ 0 };
  getPathAccelerationBounds(path_position, path_velocity, min_acceleration, max_acceleration);
  return max ? max_acceleration : min_acceleration;
}

double Trajectory::getMinMaxPhaseSlope(double path_position, double path_velocity, bool max)
{
  return getMinMaxPathAcceleration(path_position, path_velocity, max) / path_velocity;
}

double Trajectory::getAccelerationMaxPathVelocity(double path_pos) const
{
  const LimitScale scale = readPath(path_pos, true);
  const Eigen::VectorXd& config_deriv = tangent_buffer_;
  const Eigen::VectorXd& config_deriv2 = curvature_buffer_;
  // The square root is monotonic, so the least bound is the root of the least radicand. std::min keeps its first
  // argument, so a NaN radicand is skipped
  double min_radicand = std::numeric_limits<double>::infinity();
  Eigen::Index moving{ 0 };
  for (unsigned int i = 0; i < joint_num_; ++i)
  {
    if (config_deriv[i] != 0.0)
    {
      acceleration_over_tangent_[moving] = (max_acceleration_[i] * scale.acceleration) / std::abs(config_deriv[i]);
      curvature_over_tangent_[moving] = config_deriv2[i] / config_deriv[i];
      ++moving;
    }
    else if (config_deriv2[i] != 0.0)
    {
      min_radicand = std::min(min_radicand, (max_acceleration_[i] * scale.acceleration) / std::abs(config_deriv2[i]));
    }
  }
  for (Eigen::Index i = 0; i < moving; ++i)
  {
    for (Eigen::Index j = i + 1; j < moving; ++j)
    {
      const double a_ij = curvature_over_tangent_[i] - curvature_over_tangent_[j];
      if (a_ij != 0.0)
        min_radicand =
            std::min(min_radicand, (acceleration_over_tangent_[i] + acceleration_over_tangent_[j]) / std::abs(a_ij));
    }
  }
  return sqrt(min_radicand);
}

double Trajectory::getVelocityMaxPathVelocity(double path_pos) const
{
  const LimitScale scale = readPath(path_pos, false);
  return velocityLimitAlong(tangent_buffer_, max_velocity_, scale.velocity).first;
}

double Trajectory::getMaxPathVelocity(double path_pos) const
{
  return std::min(getVelocityMaxPathVelocity(path_pos), getAccelerationMaxPathVelocity(path_pos));
}

double Trajectory::getMaxPathVelocityDeriv(double path_pos, double step)
{
  if (getVelocityMaxPathVelocity(path_pos) < getAccelerationMaxPathVelocity(path_pos))
    return getVelocityMaxPathVelocityDeriv(path_pos);
  return getAccelerationMaxPathVelocityDeriv(path_pos, step);
}

double Trajectory::getAccelerationMaxPathVelocityDeriv(double path_pos, double step)
{
  return (getAccelerationMaxPathVelocity(path_pos + step) - getAccelerationMaxPathVelocity(path_pos - step)) /
         (2.0 * step);
}

std::pair<double, double> Trajectory::readOffsets(double path_pos) const
{
  // A switching point that coincides with a limit step is that step, and one that coincides with path_pos is the
  // point at path_pos: neither is a neighbour of its own
  const auto is_neighbour = [this, path_pos](const std::pair<double, bool>& switching_point) {
    const auto& [switching_pos, discontinuity] = switching_point;
    return (discontinuity || !path_.coincidesWithLimitStep(switching_pos)) && !coincide(switching_pos, path_pos);
  };
  // The switching points ascend, so the neighbour on each side is the first one that qualifies going out from path_pos
  const std::list<std::pair<double, bool>>& switching_points = path_.getSwitchingPoints();
  const auto first_not_before = std::find_if(
      switching_points.begin(), switching_points.end(), [path_pos](const auto& p) { return p.first >= path_pos; });
  const auto after_it = std::find_if(first_not_before, switching_points.end(), is_neighbour);
  const auto before_it =
      std::find_if(std::make_reverse_iterator(first_not_before), switching_points.rend(), is_neighbour);
  const double before =
      before_it == switching_points.rend() ? -std::numeric_limits<double>::infinity() : before_it->first;
  const double after = after_it == switching_points.end() ? std::numeric_limits<double>::infinity() : after_it->first;
  // Kunz & Stilman (39) and (41)-(42) take one-sided slopes on the point's own smooth piece of the limit curve, which
  // ends at the neighbouring switching point, where the curve is not smooth: a finite difference that reaches past it
  // measures the neighbour's piece
  const double h_before = std::min(EPS, (path_pos - before) / 3.0);
  const double h_after = std::min(EPS, (after - path_pos) / 3.0);
  return { h_before, h_after };
}

double Trajectory::getVelocityMaxPathVelocityDeriv(double path_pos)
{
  const LimitScale scale = readPath(path_pos, true);
  const Eigen::VectorXd& tangent = tangent_buffer_;
  double max_path_velocity = std::numeric_limits<double>::max();
  unsigned int active_constraint{ 0 };
  for (unsigned int i = 0; i < joint_num_; ++i)
  {
    const double this_max_path_velocity = (max_velocity_[i] * scale.velocity) / std::abs(tangent[i]);
    if (this_max_path_velocity < max_path_velocity)
    {
      max_path_velocity = this_max_path_velocity;
      active_constraint = i;
    }
  }
  return -((max_velocity_[active_constraint] * scale.velocity) * curvature_buffer_[active_constraint]) /
         (tangent[active_constraint] * std::abs(tangent[active_constraint]));
}

LimitScale Trajectory::readPath(double path_pos, bool curvature) const
{
  // The same bits, not only an equal value, so that a reuse gives exactly what a new read would: -0.0 equals 0.0
  const bool same_pos = path_pos == read_path_pos_ && std::signbit(path_pos) == std::signbit(read_path_pos_);
  if (same_pos && (read_curvature_ || !curvature))
    return read_scale_;
  const SegmentPosition at = path_.getSegmentPosition(path_pos);
  if (same_pos)
    at.segment->getCurvature(at.s, curvature_buffer_);
  else if (curvature)
    at.segment->getTangentAndCurvature(at.s, tangent_buffer_, curvature_buffer_);
  else
    at.segment->getTangent(at.s, tangent_buffer_);
  read_path_pos_ = path_pos;
  read_curvature_ = curvature;
  read_scale_ = at.segment->limit_scale_;
  return read_scale_;
}

bool Trajectory::isValid() const { return valid_; }

double Trajectory::getDuration() const { return trajectory_.back().time_; }

bool Trajectory::assignData(InstructionsTrajectory& trajectory, const std::vector<std::size_t>& kept) const
{
  const auto& dist_mapping = path_.getMapping();
  if (kept.size() != dist_mapping.size() || kept.size() < 2)
  {
    TESSERACT_LOG_ERROR(
        "TimeOptimalTrajectoryGeneration, {} kept waypoints for a path of {} points", kept.size(), dist_mapping.size());
    return false;
  }
  for (std::size_t j = 0; j < kept.size(); ++j)
  {
    if (kept[j] >= static_cast<std::size_t>(trajectory.size()) || (j > 0 && kept[j] <= kept[j - 1]))
    {
      TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, kept waypoint indices must increase within the trajectory");
      return false;
    }
  }

  const std::optional<std::vector<PointState>> states = getPointStates();
  if (!states)
    return false;

  const Eigen::Index dof = trajectory.dof();
  if (states->front().velocity.size() < dof)
  {
    TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, a path of {} joints for waypoints of {}",
                        states->front().velocity.size(),
                        dof);
    return false;
  }

  writePointStates(trajectory, kept, *states);
  return true;
}

std::optional<std::vector<Trajectory::PointState>> Trajectory::getPointStates(double time_offset) const
{
  const auto& dist_mapping = path_.getMapping();
  std::vector<PointState> states(dist_mapping.size());
  std::vector<PathData> path_data(dist_mapping.size());
  for (std::size_t j = 0; j < states.size(); ++j)
  {
    // The first point is at the start and the last at the end, so only the points between are looked up
    double time = 0.0;
    if (j + 1 == states.size())
      time = getDuration();
    else if (j > 0)
      time = getTime(dist_mapping[j]);
    path_data[j] = getPathData(time);
    states[j].time = time_offset + time;

    // Written as a negation so a NaN time fails too
    if (j > 0 && !(states[j].time > states[j - 1].time))
    {
      TESSERACT_LOG_ERROR("TimeOptimalTrajectoryGeneration, path point {} is timed at {}, not after the previous one "
                          "at "
                          "{}",
                          j,
                          states[j].time,
                          states[j - 1].time);
      return std::nullopt;
    }
  }

  // The path ends at the last step, which holds the end velocity exactly
  path_data.back().path_vel = trajectory_.back().path_vel_;

  for (std::size_t j = 0; j < states.size(); ++j)
  {
    states[j].velocity = getVelocity(path_data[j]);
    states[j].acceleration = getAcceleration(path_data[j]);

    // The blend's exact middle, not the timing's rounded readout of it
    if (path_.isBlended(j))
      states[j].position = path_.getConfig(dist_mapping[j]);
  }
  return states;
}

std::list<Trajectory::TrajectoryStep>::const_iterator Trajectory::getTrajectorySegment(double time) const
{
  if (time >= trajectory_.back().time_)
  {
    auto last = trajectory_.end();
    last--;
    return last;
  }

  // Restart unless time went forward; written as a negation so a NaN time restarts too, and so does any time after one
  // Any time from 0 on is past the first step, so starting after it changes nothing there, and a time before 0 or a NaN
  // gets the first interval rather than none
  if (!(time >= lookup_.time))
  {
    lookup_.time_segment = std::next(trajectory_.begin());
  }
  while (time >= lookup_.time_segment->time_)
  {
    ++lookup_.time_segment;
  }
  lookup_.time = time;
  return lookup_.time_segment;
}

std::list<Trajectory::TrajectoryStep>::const_iterator Trajectory::getTrajectorySegmentFromDist(double pos) const
{
  if (pos >= trajectory_.back().path_pos_)
  {
    auto last = trajectory_.end();
    last--;
    return last;
  }

  if (pos < 0)
    return std::next(trajectory_.begin());

  // Find the first step past pos, resuming from the last one found unless pos went back. No step before that one is
  // past the last pos, so a scan from the first step reaches it too, however the steps are ordered
  auto it = (pos >= lookup_.path_pos) ? lookup_.path_pos_segment : trajectory_.begin();
  for (; it != trajectory_.end(); ++it)
  {
    if (pos < it->path_pos_)
    {
      lookup_.path_pos = pos;
      lookup_.path_pos_segment = it;
      return it;
    }
  }

  throw std::runtime_error("Failed to find trajectory segment, this should not happen");
}

PathData Trajectory::getPathData(double time) const
{
  PathData data;

  auto it = getTrajectorySegment(time);
  auto previous = it;
  previous--;

  // At a step on a limit step, the side the acceleration is taken from is read, at the step's own velocity; before the
  // step, the position read is the largest below it, in the segment that side lies in
  if (previous != trajectory_.begin() && time == previous->time_ && path_.isLimitStep(previous->path_pos_))
  {
    const double below = justBelow(previous->path_pos_);
    if (accelerationFromBefore(path_.getLimitScale(below), path_.getLimitScale(previous->path_pos_)))
    {
      const auto before = std::prev(previous);
      data.path_acc = previous->path_acc_;
      data.path_pos = std::max(before->path_pos_, below);
      data.path_vel = previous->path_vel_;
      data.time = time;
      data.prev_path_pos = before->path_pos_;
      data.prev_path_vel = before->path_vel_;
      data.prev_time = before->time_;
      return data;
    }
  }

  // Outside the trajectory read its first or last point
  const double elapsed = std::clamp(time - previous->time_, 0.0, it->time_ - previous->time_);
  data.path_acc = it->path_acc_;
  data.path_pos = previous->path_pos_ + (elapsed * previous->path_vel_) + (0.5 * elapsed * elapsed * data.path_acc);
  data.path_vel = previous->path_vel_ + (elapsed * data.path_acc);

  // Keep the position on the step, below its end, so the path is read in the segment the step lies in
  if (it->path_pos_ > previous->path_pos_)
    data.path_pos = std::clamp(data.path_pos, previous->path_pos_, justBelow(it->path_pos_));
  data.time = time;
  data.prev_path_pos = previous->path_pos_;
  data.prev_path_vel = previous->path_vel_;
  data.prev_time = previous->time_;
  return data;
}

double Trajectory::getTime(double pos) const
{
  auto it = getTrajectorySegmentFromDist(pos);
  assert(it != trajectory_.begin());
  auto previous = it;
  previous--;

  assert(pos >= previous->path_pos_ && pos <= it->path_pos_);

  const double time_step = it->time_ - previous->time_;
  const double acceleration = it->path_acc_;

  // Solve 0.5 * acceleration * dt^2 + velocity * dt = distance for the root that is not negative, in the form that does
  // not cancel: it holds for zero acceleration, where the textbook form divides zero by zero, and for zero velocity
  const double distance = pos - previous->path_pos_;
  const double velocity = previous->path_vel_;
  const double discriminant = std::max(0.0, (velocity * velocity) + (2.0 * acceleration * distance));
  const double denominator = velocity + std::sqrt(discriminant);

  // Only at rest, within rounding of the step's start
  if (!(denominator > 0.0))
    return previous->time_;

  // Rounding can put the root just outside the step; std::max and std::min keep a NaN
  const double dt = std::min(std::max(2.0 * distance / denominator, 0.0), time_step);
  return (previous->time_ + dt);
}

Eigen::VectorXd Trajectory::getPosition(const PathData& data) const { return path_.getConfig(data.path_pos); }

Eigen::VectorXd Trajectory::getVelocity(const PathData& data) const
{
  Eigen::VectorXd velocity;
  path_.getTangent(data.path_pos, velocity);
  velocity *= data.path_vel;
  return velocity;
}

Eigen::VectorXd Trajectory::getAcceleration(const PathData& data) const
{
  // The joint acceleration along the path, d2q/dt2 = q'(s) s'' + q''(s) s'^2, which the integration bounds
  Eigen::VectorXd acceleration;
  path_.getTangent(data.path_pos, acceleration);
  acceleration *= data.path_acc;
  Eigen::VectorXd curvature;
  path_.getCurvature(data.path_pos, curvature);
  acceleration += curvature * data.path_vel * data.path_vel;
  return acceleration;
}

std::vector<std::size_t> splitIntervalsWithin(const std::vector<double>& intervals, double max_part)
{
  // Counted in double, since the quotient can be past any integer, or zero
  const double most = std::ldexp(1.0, 52);
  std::vector<std::size_t> parts;
  parts.reserve(intervals.size());
  for (double interval : intervals)
    parts.push_back(static_cast<std::size_t>(std::min(std::max(std::ceil(interval / max_part), 1.0), most)));
  return parts;
}

std::vector<std::size_t> splitIntervalsInto(const std::vector<double>& intervals, std::size_t num_parts)
{
  std::vector<std::size_t> parts(intervals.size(), 1);
  if (intervals.empty() || num_parts <= intervals.size())
    return parts;

  // Ordered by the length of the interval's parts, longest first, then by the interval, earliest first
  using PartOf = std::pair<double, std::size_t>;
  const auto shorter = [](const PartOf& a, const PartOf& b) {
    return a.first < b.first || (a.first == b.first && a.second > b.second);
  };
  std::priority_queue<PartOf, std::vector<PartOf>, decltype(shorter)> longest(shorter);
  for (std::size_t i = 0; i < intervals.size(); ++i)
    longest.emplace(intervals[i], i);
  for (std::size_t added = intervals.size(); added < num_parts; ++added)
  {
    const std::size_t i = longest.top().second;
    longest.pop();
    ++parts[i];
    longest.emplace(intervals[i] / static_cast<double>(parts[i]), i);
  }
  return parts;
}
}  // namespace totg
}  // namespace tesseract::time_parameterization
