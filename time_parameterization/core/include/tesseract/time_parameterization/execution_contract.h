/**
 * @file execution_contract.h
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
#ifndef TESSERACT_TIME_PARAMETERIZATION_EXECUTION_CONTRACT_H
#define TESSERACT_TIME_PARAMETERIZATION_EXECUTION_CONTRACT_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <functional>
#include <limits>
#include <string>
#include <vector>
#include <Eigen/Core>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/command_language/fwd.h>
#include <tesseract/kinematics/fwd.h>

namespace tesseract::time_parameterization
{
/**
 * @brief What the receiving controller does with a trajectory, and the limits it must stay within
 * @details The controller is taken to receive one position setpoint per cycle, from the first waypoint's time to the
 * last, and to hold the first and the last setpoint before and after. Its commanded velocity, acceleration and jerk are
 * then the first, second and third differences of the setpoints. The limits are the planning limits P = S - D: the
 * system limits S less the margin D that the execution layer keeps for itself.
 */
struct ControllerModel
{
  /** @brief The controller cycle, in seconds. Default: 0.004 (ABB EGM, KUKA RSI) */
  double cycle_time{ 0.004 };

  /** @brief Joint velocity limits, one per joint; empty to not check */
  Eigen::VectorXd max_velocity;
  /** @brief Joint acceleration limits, one per joint; empty to not check */
  Eigen::VectorXd max_acceleration;
  /** @brief Joint jerk limits, one per joint; empty to not check */
  Eigen::VectorXd max_jerk;

  /** @brief Joint torque (or force) limits, one per joint; empty to not check. Needs inverse_dynamics. */
  Eigen::VectorXd max_torque;

  /**
   * @brief The joint torques that produce a motion: tau(q, v, a), gravity included. For example the inverse dynamics
   * of the rigid-body model the toppra component builds from the scene graph. It is evaluated at every setpoint with
   * the velocity and acceleration the controller commands there, the central differences of the setpoints.
   */
  std::function<Eigen::VectorXd(const Eigen::VectorXd& q, const Eigen::VectorXd& v, const Eigen::VectorXd& a)>
      inverse_dynamics;

  /** @brief Tool speed limit in m/s, checked when a joint group and a tool link are given; infinite to not check */
  double max_tool_speed{ std::numeric_limits<double>::infinity() };
  /** @brief Tool acceleration limit in m/s^2, checked like the tool speed; infinite to not check */
  double max_tool_acceleration{ std::numeric_limits<double>::infinity() };
  /** @brief The link whose origin is the tool point; empty to not check tool limits */
  std::string tool_link;
};

/** @brief The largest use of one limit over the setpoints: one at the limit */
struct LimitUse
{
  /** @brief The use, value divided by limit; zero if not checked */
  double ratio{ 0 };
  /** @brief Time from the start of the program at which it occurs */
  double time{ 0 };
  /** @brief The joint it occurs on; -1 for tool limits or if not checked */
  Eigen::Index joint{ -1 };
};

/** @brief The outcome of checkExecutionContract */
struct ExecutionContractReport
{
  /** @brief How far any setpoint lies outside the joint position limits of the group, in joint units; zero if inside */
  double position_excess{ 0 };
  LimitUse velocity;
  LimitUse acceleration;
  LimitUse jerk;
  LimitUse torque;
  LimitUse tool_speed;
  LimitUse tool_acceleration;
  /** @brief The number of setpoints the controller receives */
  std::size_t setpoints{ 0 };
  /** @brief Why the program could not be checked; empty if it was */
  std::string error;

  /**
   * @brief True if the program could be checked and every limit holds
   * @param tolerance Use beyond one that is still accepted, e.g. for the round-off of the differences
   */
  bool satisfied(double tolerance = 1e-3) const;
};

/**
 * @brief Checks a time-parameterized program on the setpoints a controller receives
 * @details The program is interpolated between its waypoints as its time parameterization wrote it: quintic Hermite
 * through position, velocity and acceleration, cubic Hermite where accelerations are missing, linear where velocities
 * are missing too. It is sampled once per controller cycle, and every limit of @p controller is checked on the
 * differences of those setpoints, including the setpoints held before the start and after the end, so a trajectory
 * that does not start and end at rest shows as a step in velocity. The planner's own model of the motion is not used.
 * @param program A program whose move instructions carry state waypoints with times
 * @param controller The controller and the limits to check against
 * @param group For joint position limits and, with ControllerModel::tool_link, tool limits; may be nullptr
 * @return The largest use of every limit, and where
 */
ExecutionContractReport checkExecutionContract(const tesseract::command_language::CompositeInstruction& program,
                                               const ControllerModel& controller,
                                               const tesseract::kinematics::JointGroup* group = nullptr);

}  // namespace tesseract::time_parameterization

#endif  // TESSERACT_TIME_PARAMETERIZATION_EXECUTION_CONTRACT_H
