/**
 * @file arc_length_events.cpp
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

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <boost/math/quadrature/gauss.hpp>
#include <boost/math/tools/toms748_solve.hpp>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/arc_length_events.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/environment/environment.h>
#include <tesseract/kinematics/joint_group.h>

using namespace tesseract::command_language;

namespace tesseract::time_parameterization
{
namespace
{
/** @brief The number of polynomial coefficients of a piece: quintic */
constexpr Eigen::Index NUM_COEFFICIENTS = 6;

/**
 * @brief The coefficients, in u = (t - t0) / h, of the polynomial between two waypoints
 * @details The quintic Hermite polynomial through position, velocity and acceleration at both ends; the cubic Hermite
 * polynomial if either end has no acceleration; the straight line if either end has no velocity.
 */
Eigen::MatrixXd hermiteCoefficients(const StateWaypointPoly& from, const StateWaypointPoly& to, double h)
{
  const Eigen::Index dof = from.getPosition().size();
  const Eigen::VectorXd& p0 = from.getPosition();
  const Eigen::VectorXd delta = to.getPosition() - p0;
  const bool velocities = from.getVelocity().size() == dof && to.getVelocity().size() == dof;
  const bool accelerations = velocities && from.getAcceleration().size() == dof && to.getAcceleration().size() == dof;

  Eigen::MatrixXd c = Eigen::MatrixXd::Zero(dof, NUM_COEFFICIENTS);
  c.col(0) = p0;
  if (!velocities)
  {
    c.col(1) = delta;
    return c;
  }

  const Eigen::VectorXd v0 = from.getVelocity() * h;
  const Eigen::VectorXd v1 = to.getVelocity() * h;
  c.col(1) = v0;
  if (!accelerations)
  {
    c.col(2) = (3.0 * delta) - (2.0 * v0) - v1;
    c.col(3) = (-2.0 * delta) + v0 + v1;
    return c;
  }

  const Eigen::VectorXd a0 = from.getAcceleration() * h * h;
  const Eigen::VectorXd a1 = to.getAcceleration() * h * h;
  c.col(2) = 0.5 * a0;
  c.col(3) = (10.0 * delta) - (6.0 * v0) - (4.0 * v1) - (1.5 * a0) + (0.5 * a1);
  c.col(4) = (-15.0 * delta) + (8.0 * v0) + (7.0 * v1) + (1.5 * a0) - a1;
  c.col(5) = (6.0 * delta) - (3.0 * v0) - (3.0 * v1) - (0.5 * a0) + (0.5 * a1);
  return c;
}

const StateWaypointPoly& stateWaypoint(const InstructionPoly& instruction, std::size_t index)
{
  const auto& waypoint = instruction.as<MoveInstructionPoly>().getWaypoint();
  if (!waypoint.isStateWaypoint())
    throw std::runtime_error("TcpArcLength: move " + std::to_string(index) +
                             " does not hold a state waypoint; parameterize the program first");
  return waypoint.as<StateWaypointPoly>();
}

std::size_t countMoves(const InstructionPoly& instruction)
{
  if (instruction.isMoveInstruction())
    return 1;
  if (instruction.isCompositeInstruction())
    return instruction.as<CompositeInstruction>().flatten(moveFilter).size();
  return 0;
}
}  // namespace

TcpArcLength::TcpArcLength(const CompositeInstruction& program,
                           const tesseract::environment::Environment& env,
                           int subdivisions)
{
  if (subdivisions < 1)
    throw std::runtime_error("TcpArcLength: subdivisions must be at least one");

  const auto flattened = program.flatten(moveFilter);
  if (flattened.size() < 2)
    throw std::runtime_error("TcpArcLength: the program needs at least two moves");

  const tesseract::common::ManipulatorInfo& manip_info = program.getManipulatorInfo();
  if (manip_info.empty())
    throw std::runtime_error("TcpArcLength: the program has no manipulator info");

  joint_group_ = env.getJointGroup(manip_info.manipulator);
  if (joint_group_ == nullptr)
    throw std::runtime_error("TcpArcLength: the environment has no joint group '" + manip_info.manipulator + "'");
  tcp_frame_ = manip_info.tcp_frame;
  tcp_point_ = env.findTCPOffset(manip_info).translation();

  const Eigen::Index dof = joint_group_->numJoints();
  waypoint_times_.reserve(flattened.size());
  for (std::size_t i = 0; i < flattened.size(); ++i)
  {
    const StateWaypointPoly& swp = stateWaypoint(flattened[i].get(), i);
    if (swp.getPosition().size() != dof)
      throw std::runtime_error("TcpArcLength: move " + std::to_string(i) + " has " +
                               std::to_string(swp.getPosition().size()) + " joints, the joint group " +
                               std::to_string(dof));
    if (i > 0 && !(swp.getTime() > waypoint_times_.back()))
      throw std::runtime_error("TcpArcLength: the times of the program must strictly increase, but move " +
                               std::to_string(i) + " is not later than the one before it");
    waypoint_times_.push_back(swp.getTime());
  }

  for (std::size_t i = 0; i + 1 < flattened.size(); ++i)
  {
    Piece piece;
    piece.t0 = waypoint_times_[i];
    piece.t1 = waypoint_times_[i + 1];
    piece.coefficients = hermiteCoefficients(
        stateWaypoint(flattened[i].get(), i), stateWaypoint(flattened[i + 1].get(), i + 1), piece.t1 - piece.t0);
    pieces_.push_back(std::move(piece));
  }

  // The table of cumulative arc length, every piece split into equal parts
  node_times_.push_back(waypoint_times_.front());
  node_arc_lengths_.push_back(0.0);
  waypoint_arc_lengths_.push_back(0.0);
  for (std::size_t p = 0; p < pieces_.size(); ++p)
  {
    const double step = (pieces_[p].t1 - pieces_[p].t0) / subdivisions;
    for (int k = 1; k <= subdivisions; ++k)
    {
      const double t = (k == subdivisions) ? pieces_[p].t1 : pieces_[p].t0 + (k * step);
      node_pieces_.push_back(p);
      node_arc_lengths_.push_back(node_arc_lengths_.back() + integrate(node_times_.size() - 1, t));
      node_times_.push_back(t);
    }
    waypoint_arc_lengths_.push_back(node_arc_lengths_.back());
  }

  // Segments: the top-level children, each starting where the previous one ends
  std::size_t moves = 0;
  for (const auto& child : program.getInstructions())
  {
    const std::size_t start = (moves == 0) ? 0 : moves - 1;
    moves += countMoves(child);
    segments_.emplace_back(start, (moves == 0) ? 0 : moves - 1);
  }
}

double TcpArcLength::startTime() const { return waypoint_times_.front(); }

double TcpArcLength::endTime() const { return waypoint_times_.back(); }

double TcpArcLength::length() const { return node_arc_lengths_.back(); }

std::size_t TcpArcLength::numSegments() const { return segments_.size(); }

Eigen::Vector2d TcpArcLength::segmentTimes(std::size_t segment) const
{
  const auto& s = segments_.at(segment);
  return { waypoint_times_[s.first], waypoint_times_[s.second] };
}

Eigen::Vector2d TcpArcLength::segmentArcLengths(std::size_t segment) const
{
  const auto& s = segments_.at(segment);
  return { waypoint_arc_lengths_[s.first], waypoint_arc_lengths_[s.second] };
}

std::size_t TcpArcLength::findPiece(double time) const
{
  // Negated so that NaN is rejected too
  if (!(time >= startTime() && time <= endTime()))  // NOLINT(readability-simplify-boolean-expr)
    throw std::out_of_range("TcpArcLength: time " + std::to_string(time) + " lies outside the trajectory [" +
                            std::to_string(startTime()) + ", " + std::to_string(endTime()) + "]");
  const auto it = std::upper_bound(waypoint_times_.begin(), waypoint_times_.end(), time);
  const auto index = static_cast<std::size_t>(std::distance(waypoint_times_.begin(), it));
  return std::min(index == 0 ? 0 : index - 1, pieces_.size() - 1);
}

std::pair<Eigen::VectorXd, Eigen::VectorXd> TcpArcLength::state(std::size_t piece, double time) const
{
  const Piece& p = pieces_[piece];
  const double h = p.t1 - p.t0;
  const double u = (time - p.t0) / h;
  // Horner's scheme for the position and its derivative in u
  Eigen::VectorXd position = p.coefficients.col(NUM_COEFFICIENTS - 1);
  Eigen::VectorXd derivative = Eigen::VectorXd::Zero(position.size());
  for (Eigen::Index k = NUM_COEFFICIENTS - 2; k >= 0; --k)
  {
    derivative = (derivative * u) + position;
    position = (position * u) + p.coefficients.col(k);
  }
  return { position, derivative / h };
}

double TcpArcLength::speed(std::size_t piece, double time) const
{
  const auto [position, velocity] = state(piece, time);
  const Eigen::MatrixXd jacobian = joint_group_->calcJacobian(position, tcp_frame_, tcp_point_);
  return (jacobian.topRows(3) * velocity).norm();
}

double TcpArcLength::integrate(std::size_t node, double time) const
{
  const std::size_t piece = node_pieces_[node];
  return boost::math::quadrature::gauss<double, 7>::integrate(
      [this, piece](double t) { return speed(piece, t); }, node_times_[node], time);
}

double TcpArcLength::arcLength(double time) const
{
  findPiece(time);  // range check
  const auto it = std::upper_bound(node_times_.begin(), node_times_.end(), time);
  const auto node =
      std::min(static_cast<std::size_t>(std::distance(node_times_.begin(), it)) - 1, node_times_.size() - 2);
  return node_arc_lengths_[node] + integrate(node, time);
}

double TcpArcLength::time(double arc_length) const
{
  // Negated so that NaN is rejected too
  if (!(arc_length >= 0.0 && arc_length <= length()))  // NOLINT(readability-simplify-boolean-expr)
    throw std::out_of_range("TcpArcLength: arc length " + std::to_string(arc_length) +
                            " lies outside the trajectory [0, " + std::to_string(length()) + "]");

  // The first node at or past the arc length; the TCP passes it in the node interval before
  const auto it = std::lower_bound(node_arc_lengths_.begin(), node_arc_lengths_.end(), arc_length);
  const auto node = static_cast<std::size_t>(std::distance(node_arc_lengths_.begin(), it));
  if (node_arc_lengths_[node] == arc_length)
    return node_times_[node];

  // Arc length increases monotonically through the interval, so the remainder has a single sign change in it
  const std::size_t from = node - 1;
  auto remainder = [this, from, arc_length](double t) {
    return node_arc_lengths_[from] + integrate(from, t) - arc_length;
  };
  std::uintmax_t max_iterations = 100;
  const auto bracket = boost::math::tools::toms748_solve(remainder,
                                                         node_times_[from],
                                                         node_times_[node],
                                                         node_arc_lengths_[from] - arc_length,
                                                         node_arc_lengths_[node] - arc_length,
                                                         boost::math::tools::eps_tolerance<double>(),
                                                         max_iterations);
  return 0.5 * (bracket.first + bracket.second);
}

Eigen::VectorXd TcpArcLength::position(double time) const { return state(findPiece(time), time).first; }

Eigen::Vector3d TcpArcLength::tcpPosition(double time) const
{
  const tesseract::common::LinkIdTransformMap transforms = joint_group_->calcFwdKin(position(time));
  return transforms.at(tcp_frame_) * tcp_point_;
}

std::vector<ResolvedTrajectoryEvent> resolveTrajectoryEvents(const TcpArcLength& arc_length,
                                                             const std::vector<TrajectoryEvent>& events)
{
  std::vector<ResolvedTrajectoryEvent> resolved;
  resolved.reserve(events.size());
  for (const TrajectoryEvent& event : events)
  {
    ResolvedTrajectoryEvent result;
    result.event = event;
    if (event.segment >= arc_length.numSegments())
    {
      result.status = TrajectoryEventStatus::INVALID_SEGMENT;
      resolved.push_back(std::move(result));
      continue;
    }

    const bool from_start = event.anchor == TrajectoryEventAnchor::SEGMENT_START;
    const double direction = from_start ? 1.0 : -1.0;
    if (event.position_type == TrajectoryEventPositionType::ARC_LENGTH)
    {
      const Eigen::Vector2d bounds = arc_length.segmentArcLengths(event.segment);
      result.arc_length = (from_start ? bounds[0] : bounds[1]) + (direction * event.position);
      if (result.arc_length < 0.0)
        result.status = TrajectoryEventStatus::BEFORE_START;
      else if (result.arc_length > arc_length.length())
        result.status = TrajectoryEventStatus::AFTER_END;
      else
      {
        double time = arc_length.time(result.arc_length);
        // Where the TCP stands still at the start of the segment, the event belongs to the segment
        if (result.arc_length >= bounds[0] && result.arc_length <= bounds[1])
          time = std::max(time, arc_length.segmentTimes(event.segment)[0]);
        result.time = time + event.time_offset;
      }
    }
    else
    {
      const Eigen::Vector2d bounds = arc_length.segmentTimes(event.segment);
      const double time = (from_start ? bounds[0] : bounds[1]) + (direction * event.position);
      result.time = time + event.time_offset;
      if (time < arc_length.startTime())
        result.status = TrajectoryEventStatus::BEFORE_START;
      else if (time > arc_length.endTime())
        result.status = TrajectoryEventStatus::AFTER_END;
      else
        result.arc_length = arc_length.arcLength(time);
    }

    if (result.status == TrajectoryEventStatus::RESOLVED)
    {
      if (result.time < arc_length.startTime())
        result.status = TrajectoryEventStatus::BEFORE_START;
      else if (result.time > arc_length.endTime())
        result.status = TrajectoryEventStatus::AFTER_END;
    }
    resolved.push_back(std::move(result));
  }
  return resolved;
}

std::vector<ResolvedTrajectoryEvent> resolveTrajectoryEvents(const CompositeInstruction& program,
                                                             const tesseract::environment::Environment& env,
                                                             const std::vector<TrajectoryEvent>& events)
{
  return resolveTrajectoryEvents(TcpArcLength(program, env), events);
}
}  // namespace tesseract::time_parameterization
