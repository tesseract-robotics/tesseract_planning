/**
 * @file arc_length_events.h
 * @brief Process events specified along the TCP path of a time-parameterized program, resolved to trajectory times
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
#ifndef TESSERACT_TIME_PARAMETERIZATION_ARC_LENGTH_EVENTS_H
#define TESSERACT_TIME_PARAMETERIZATION_ARC_LENGTH_EVENTS_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <cstddef>
#include <limits>
#include <memory>
#include <utility>
#include <vector>
#include <Eigen/Core>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/any_poly.h>
#include <tesseract/common/types.h>
#include <tesseract/command_language/fwd.h>
#include <tesseract/environment/fwd.h>
#include <tesseract/kinematics/fwd.h>

namespace tesseract::time_parameterization
{
/**
 * @brief The cumulative arc length of the TCP along a time-parameterized program, as a function of time
 *
 * The motion between two consecutive waypoints is the interpolation their stored states imply: the quintic Hermite
 * polynomial through position, velocity and acceleration at both ends, or the cubic Hermite polynomial where the
 * accelerations are missing, or a straight line in joint space where the velocities are missing too. Any time
 * parameterization that writes positions, velocities, accelerations and times is accepted.
 *
 * The arc length is the integral of the translational TCP speed, the norm of the linear rows of the Jacobian of the
 * manipulator at its TCP times the joint velocity. It is measured relative to the base link of the joint group. Each
 * interval between waypoints is split into equal parts integrated with 7-point Gauss-Legendre quadrature, which is
 * exact where the speed is a polynomial of degree up to 13 in time (a joint rotating at constant or uniformly
 * changing rate about a fixed axis, for example) and otherwise converges at order 14 in the step. A time at a given
 * arc length is found by bracketing in the table of nodes and solving the monotone remainder with TOMS 748 to full
 * double precision.
 *
 * Segments are the top-level children of the program: a composite child is the motion that ends at its last move, a
 * move child is the motion that ends at it. Each segment starts where the previous one ends, the first one at the
 * first move of the program.
 */
class TcpArcLength
{
public:
  using Ptr = std::shared_ptr<TcpArcLength>;
  using ConstPtr = std::shared_ptr<const TcpArcLength>;

  /**
   * @brief Builds the arc length table of a time-parameterized program
   * @param program The program, with joint state waypoints whose times strictly increase. The joint order of the
   * waypoints must be the joint order of the manipulator's joint group.
   * @param env The environment, which provides the joint group and the TCP offset of the program's manipulator info
   * @param subdivisions The number of equal parts each interval between waypoints is integrated in, at least one
   * @throws std::runtime_error If the program has fewer than two moves, its times do not strictly increase, its states
   * do not match the joint group, or subdivisions is less than one
   */
  TcpArcLength(const tesseract::command_language::CompositeInstruction& program,
               const tesseract::environment::Environment& env,
               int subdivisions = 4);

  /** @brief The time of the first waypoint */
  double startTime() const;

  /** @brief The time of the last waypoint */
  double endTime() const;

  /** @brief The arc length of the whole program */
  double length() const;

  /** @brief The number of segments, the top-level children of the program */
  std::size_t numSegments() const;

  /** @brief The times at which the segment starts and ends. @throws std::out_of_range For an invalid segment */
  Eigen::Vector2d segmentTimes(std::size_t segment) const;

  /** @brief The arc lengths at which the segment starts and ends. @throws std::out_of_range For an invalid segment */
  Eigen::Vector2d segmentArcLengths(std::size_t segment) const;

  /**
   * @brief The arc length travelled by the TCP from the start of the program until the given time
   * @throws std::out_of_range If the time lies outside [startTime(), endTime()]
   */
  double arcLength(double time) const;

  /**
   * @brief The earliest time at which the TCP has travelled the given arc length from the start of the program
   * @throws std::out_of_range If the arc length lies outside [0, length()]
   */
  double time(double arc_length) const;

  /** @brief The joint positions at the given time. @throws std::out_of_range Outside [startTime(), endTime()] */
  Eigen::VectorXd position(double time) const;

  /** @brief The TCP position relative to the base link of the joint group at the given time */
  Eigen::Vector3d tcpPosition(double time) const;

private:
  /** @brief The interpolating polynomial between two waypoints, in the normalized time u = (t - t0) / (t1 - t0) */
  struct Piece
  {
    double t0{ 0 };
    double t1{ 0 };
    /** @brief One column per power of u, from the constant term upwards */
    Eigen::MatrixXd coefficients;
  };

  std::shared_ptr<const tesseract::kinematics::JointGroup> joint_group_;
  tesseract::common::LinkId tcp_frame_;
  Eigen::Vector3d tcp_point_{ Eigen::Vector3d::Zero() };
  std::vector<Piece> pieces_;
  /** @brief The piece each node interval lies in */
  std::vector<std::size_t> node_pieces_;
  /** @brief The node times of the table, every interval between waypoints split into equal parts */
  std::vector<double> node_times_;
  /** @brief The cumulative arc length at each node */
  std::vector<double> node_arc_lengths_;
  /** @brief The waypoint index at which each segment starts and ends */
  std::vector<std::pair<std::size_t, std::size_t>> segments_;
  std::vector<double> waypoint_times_;
  std::vector<double> waypoint_arc_lengths_;

  std::size_t findPiece(double time) const;
  /** @brief The joint positions and velocities on a piece at the given time */
  std::pair<Eigen::VectorXd, Eigen::VectorXd> state(std::size_t piece, double time) const;
  /** @brief The translational TCP speed on a piece at the given time */
  double speed(std::size_t piece, double time) const;
  /** @brief The arc length travelled between a node and a later time within the next node interval */
  double integrate(std::size_t node, double time) const;
};

/** @brief The point an event's position is measured from */
enum class TrajectoryEventAnchor
{
  /** @brief Measured forwards from the start of the segment */
  SEGMENT_START,
  /** @brief Measured backwards from the end of the segment */
  SEGMENT_END
};

/** @brief The quantity an event's position is given in */
enum class TrajectoryEventPositionType
{
  /** @brief Arc length of the TCP path, in metres */
  ARC_LENGTH,
  /** @brief Time, in seconds */
  TIME
};

/**
 * @brief A process event placed on the TCP path of a program, such as switching a tool on or off
 *
 * The event happens when the TCP passes the point at the given arc length (or time) from the anchor of the segment,
 * shifted by the time offset; a negative offset compensates actuator latency. Events travel beside the program; the
 * command language does not change.
 */
struct TrajectoryEvent
{
  /** @brief The index of the segment, a top-level child of the program */
  std::size_t segment{ 0 };
  TrajectoryEventAnchor anchor{ TrajectoryEventAnchor::SEGMENT_START };
  TrajectoryEventPositionType position_type{ TrajectoryEventPositionType::ARC_LENGTH };
  /** @brief The distance from the anchor, forwards from a start and backwards from an end. A negative value lies on
   * the other side of the anchor, in the neighbouring segment. */
  double position{ 0 };
  /** @brief Added to the time at which the TCP passes the position, in seconds */
  double time_offset{ 0 };
  /** @brief Whatever the caller needs to act on the event; copied to the result unchanged */
  tesseract::common::AnyPoly payload;
};

/** @brief Whether an event could be placed in the trajectory */
enum class TrajectoryEventStatus
{
  RESOLVED,
  /** @brief The segment index is not a top-level child of the program */
  INVALID_SEGMENT,
  /** @brief The position, or the time after applying the offset, lies before the start of the program */
  BEFORE_START,
  /** @brief The position, or the time after applying the offset, lies after the end of the program */
  AFTER_END
};

/** @brief An event resolved to a trajectory time */
struct ResolvedTrajectoryEvent
{
  TrajectoryEventStatus status{ TrajectoryEventStatus::RESOLVED };
  /** @brief The time of the event, offset included, never clamped. NaN only if the event is given as an arc length
   * that lies outside the program, or its segment is invalid. */
  double time{ std::numeric_limits<double>::quiet_NaN() };
  /** @brief The arc length from the start of the program at which the event is placed, before the offset, never
   * clamped. NaN only if the event is given as a time that lies outside the program, or its segment is invalid. */
  double arc_length{ std::numeric_limits<double>::quiet_NaN() };
  TrajectoryEvent event;
};

/**
 * @brief Resolves events to the times at which they happen
 * @details Events that cannot be placed are reported through their status, in the position of the input; they are
 * not clamped to the program and not dropped.
 * @param arc_length The arc length table of the time-parameterized program
 * @param events The events
 * @return One result per event, in the order of the input
 */
std::vector<ResolvedTrajectoryEvent> resolveTrajectoryEvents(const TcpArcLength& arc_length,
                                                             const std::vector<TrajectoryEvent>& events);

/** @copydoc resolveTrajectoryEvents(const TcpArcLength&, const std::vector<TrajectoryEvent>&) */
std::vector<ResolvedTrajectoryEvent>
resolveTrajectoryEvents(const tesseract::command_language::CompositeInstruction& program,
                        const tesseract::environment::Environment& env,
                        const std::vector<TrajectoryEvent>& events);
}  // namespace tesseract::time_parameterization

#endif  // TESSERACT_TIME_PARAMETERIZATION_ARC_LENGTH_EVENTS_H
