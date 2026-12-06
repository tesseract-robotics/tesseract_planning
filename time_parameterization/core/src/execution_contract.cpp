/**
 * @file execution_contract.cpp
 * @brief Checks a timed program on the setpoints a robot controller receives
 *
 * @author Jelle Feringa
 * @date December 6, 2026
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
#include <utility>
#include <boost/math/interpolators/cubic_hermite.hpp>
#include <boost/math/interpolators/quintic_hermite.hpp>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/execution_contract.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/common/kinematic_limits.h>
#include <tesseract/common/types.h>
#include <tesseract/kinematics/joint_group.h>

namespace tesseract::time_parameterization
{
namespace
{
/** @brief The waypoints of a timed program, with repeated times dropped */
struct Waypoints
{
  std::vector<double> time;
  std::vector<Eigen::VectorXd> position;
  std::vector<Eigen::VectorXd> velocity;
  std::vector<Eigen::VectorXd> acceleration;
  bool has_velocity{ true };
  bool has_acceleration{ true };
};

Waypoints readWaypoints(const tesseract::command_language::CompositeInstruction& program, std::string& error)
{
  Waypoints w;
  for (const auto& instruction : program.flatten(tesseract::command_language::moveFilter))
  {
    const auto& move = instruction.get().as<tesseract::command_language::MoveInstructionPoly>();
    if (!move.getWaypoint().isStateWaypoint())
    {
      error = "a move instruction does not carry a state waypoint";
      return w;
    }
    const auto& state = move.getWaypoint().as<tesseract::command_language::StateWaypointPoly>();
    if (!w.time.empty())
    {
      if (state.getTime() < w.time.back())
      {
        error = "the waypoint times decrease";
        return w;
      }
      if (state.getTime() == w.time.back())
        continue;  // a repeated waypoint, as a planner writes at a segment boundary
    }
    w.time.push_back(state.getTime());
    w.position.push_back(state.getPosition());
    w.velocity.push_back(state.getVelocity());
    w.acceleration.push_back(state.getAcceleration());
    w.has_velocity = w.has_velocity && state.getVelocity().size() == state.getPosition().size();
    w.has_acceleration = w.has_acceleration && state.getAcceleration().size() == state.getPosition().size();
  }
  if (w.time.size() < 2)
    error = "the program needs at least two waypoints at different times";
  return w;
}

/** @brief One interpolant per joint, of the order the waypoints support */
std::vector<std::function<double(double)>> interpolate(const Waypoints& w)
{
  const auto dof = static_cast<std::size_t>(w.position.front().size());
  std::vector<std::function<double(double)>> joints;
  joints.reserve(dof);
  for (std::size_t j = 0; j < dof; ++j)
  {
    const auto component = [j](const std::vector<Eigen::VectorXd>& values) {
      std::vector<double> out;
      out.reserve(values.size());
      for (const Eigen::VectorXd& v : values)
        out.push_back(v[static_cast<Eigen::Index>(j)]);
      return out;
    };
    if (w.has_velocity && w.has_acceleration)
    {
      auto spline = std::make_shared<boost::math::interpolators::quintic_hermite<std::vector<double>>>(
          std::vector<double>(w.time), component(w.position), component(w.velocity), component(w.acceleration));
      joints.emplace_back([spline](double t) { return (*spline)(t); });
    }
    else if (w.has_velocity)
    {
      auto spline = std::make_shared<boost::math::interpolators::cubic_hermite<std::vector<double>>>(
          std::vector<double>(w.time), component(w.position), component(w.velocity));
      joints.emplace_back([spline](double t) { return (*spline)(t); });
    }
    else
    {
      joints.emplace_back([&w, values = component(w.position)](double t) {
        const auto it = std::upper_bound(w.time.begin(), w.time.end(), t);
        const auto k = static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(
            std::distance(w.time.begin(), it) - 1, 0, static_cast<std::ptrdiff_t>(w.time.size()) - 2));
        const double s = (t - w.time[k]) / (w.time[k + 1] - w.time[k]);
        return values[k] + (s * (values[k + 1] - values[k]));
      });
    }
  }
  return joints;
}

void record(LimitUse& use, double ratio, double time, Eigen::Index joint)
{
  if (ratio > use.ratio)
    use = LimitUse{ ratio, time, joint };
}
}  // namespace

bool ExecutionContractReport::satisfied(double tolerance) const
{
  const double bound = 1.0 + tolerance;
  return error.empty() && position_excess <= 0.0 && velocity.ratio <= bound && acceleration.ratio <= bound &&
         jerk.ratio <= bound && torque.ratio <= bound && tool_speed.ratio <= bound && tool_acceleration.ratio <= bound;
}

ExecutionContractReport checkExecutionContract(const tesseract::command_language::CompositeInstruction& program,
                                               const ControllerModel& controller,
                                               const tesseract::kinematics::JointGroup* group)
{
  ExecutionContractReport report;
  if (!(controller.cycle_time > 0.0))
  {
    report.error = "the controller cycle must be positive";
    return report;
  }

  const Waypoints w = readWaypoints(program, report.error);
  if (!report.error.empty())
    return report;
  const Eigen::Index dof = w.position.front().size();
  for (const Eigen::VectorXd* limits :
       { &controller.max_velocity, &controller.max_acceleration, &controller.max_jerk, &controller.max_torque })
  {
    if (limits->size() != 0 && limits->size() != dof)
    {
      report.error = "a joint limit vector does not have one entry per joint";
      return report;
    }
  }
  if (controller.max_torque.size() != 0 && !controller.inverse_dynamics)
  {
    report.error = "torque limits need the inverse dynamics";
    return report;
  }

  // The setpoints: one per cycle from the first waypoint's time, the last waypoint included, with three copies of the
  // first before and of the last after, which the controller holds
  const std::vector<std::function<double(double)>> joints = interpolate(w);
  const double t0 = w.time.front();
  const double t1 = w.time.back();
  const auto cycles = static_cast<Eigen::Index>(std::ceil(((t1 - t0) / controller.cycle_time) - 1e-9));
  constexpr Eigen::Index HOLD = 3;
  const Eigen::Index count = cycles + 1 + (2 * HOLD);
  Eigen::MatrixXd q(dof, count);
  Eigen::VectorXd times(count);
  for (Eigen::Index n = 0; n < count; ++n)
  {
    const double t = std::clamp(t0 + (static_cast<double>(n - HOLD) * controller.cycle_time), t0, t1);
    times[n] = t - t0;
    for (Eigen::Index j = 0; j < dof; ++j)
      q(j, n) = joints[static_cast<std::size_t>(j)](t);
  }
  q.col(HOLD) = w.position.front();
  q.col(count - 1 - HOLD) = w.position.back();
  for (Eigen::Index n = 0; n < HOLD; ++n)
  {
    q.col(n) = q.col(HOLD);
    q.col(count - 1 - n) = q.col(count - 1 - HOLD);
  }
  report.setpoints = static_cast<std::size_t>(cycles + 1);

  // Joint position limits
  if (group != nullptr)
  {
    const Eigen::MatrixX2d bounds = group->getLimits().joint_limits;
    for (Eigen::Index j = 0; j < dof; ++j)
    {
      report.position_excess = std::max(report.position_excess, bounds(j, 0) - q.row(j).minCoeff());
      report.position_excess = std::max(report.position_excess, q.row(j).maxCoeff() - bounds(j, 1));
    }
  }

  // Joint velocity, acceleration and jerk, as the first, second and third differences of the setpoints
  const double dt = controller.cycle_time;
  for (Eigen::Index n = 0; n + 3 < count; ++n)
  {
    const Eigen::VectorXd v = (q.col(n + 1) - q.col(n)) / dt;
    const Eigen::VectorXd a = (q.col(n + 2) - (2.0 * q.col(n + 1)) + q.col(n)) / (dt * dt);
    const Eigen::VectorXd jerk =
        (q.col(n + 3) - (3.0 * q.col(n + 2)) + (3.0 * q.col(n + 1)) - q.col(n)) / (dt * dt * dt);
    for (Eigen::Index j = 0; j < dof; ++j)
    {
      if (controller.max_velocity.size() != 0)
        record(report.velocity, std::abs(v[j]) / controller.max_velocity[j], times[n], j);
      if (controller.max_acceleration.size() != 0)
        record(report.acceleration, std::abs(a[j]) / controller.max_acceleration[j], times[n + 1], j);
      if (controller.max_jerk.size() != 0)
        record(report.jerk, std::abs(jerk[j]) / controller.max_jerk[j], times[n + 1], j);
    }
  }

  // Joint torque, from the inverse dynamics at each setpoint with the commanded velocity and acceleration there
  if (controller.max_torque.size() != 0)
  {
    for (Eigen::Index n = 1; n + 1 < count; ++n)
    {
      const Eigen::VectorXd v = (q.col(n + 1) - q.col(n - 1)) / (2.0 * dt);
      const Eigen::VectorXd a = (q.col(n + 1) - (2.0 * q.col(n)) + q.col(n - 1)) / (dt * dt);
      const Eigen::VectorXd tau = controller.inverse_dynamics(q.col(n), v, a);
      if (tau.size() != dof)
      {
        report.error = "the inverse dynamics does not return one torque per joint";
        return report;
      }
      for (Eigen::Index j = 0; j < dof; ++j)
        record(report.torque, std::abs(tau[j]) / controller.max_torque[j], times[n], j);
    }
  }

  // Tool speed and acceleration, by forward kinematics of the setpoints
  const bool tool_limits = std::isfinite(controller.max_tool_speed) || std::isfinite(controller.max_tool_acceleration);
  if (group != nullptr && !controller.tool_link.empty() && tool_limits)
  {
    const tesseract::common::LinkId tool(controller.tool_link);
    Eigen::Matrix3Xd p(3, count);
    for (Eigen::Index n = 0; n < count; ++n)
      p.col(n) = group->calcFwdKin(q.col(n)).at(tool).translation();
    for (Eigen::Index n = 0; n + 2 < count; ++n)
    {
      const double speed = (p.col(n + 1) - p.col(n)).norm() / dt;
      const double acceleration = (p.col(n + 2) - (2.0 * p.col(n + 1)) + p.col(n)).norm() / (dt * dt);
      record(report.tool_speed, speed / controller.max_tool_speed, times[n], -1);
      record(report.tool_acceleration, acceleration / controller.max_tool_acceleration, times[n + 1], -1);
    }
  }
  return report;
}

}  // namespace tesseract::time_parameterization
