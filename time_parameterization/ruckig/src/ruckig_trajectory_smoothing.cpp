/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, PickNik Robotics
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice,
 *   this list of conditions and the following disclaimer in the documentation
 *   and/or other materials provided with the distribution.
 *
 * * Neither the name of the copyright holder nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *******************************************************************************/

/* Author: Jack Center, Wyatt Rees, Andy Zelenak, Stephanie Eng, Levi Armstrong */

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <memory>
#include <tesseract/common/logging.h>
#include <cassert>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/ruckig/ruckig_trajectory_smoothing.h>
#include <tesseract/time_parameterization/ruckig/ruckig_trajectory_smoothing_profiles.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/common/kinematic_limits.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/environment/environment.h>

// Ruckig is linked statically. Hide the code its headers instantiate here, so that another Ruckig loaded in the same
// process neither binds to it nor replaces it. Include the standard headers Ruckig uses first: library functions
// declared hidden do not link.
#include <algorithm>
#include <array>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <exception>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <vector>
#ifdef __GNUC__
#pragma GCC visibility push(hidden)
#endif
#include <ruckig/input_parameter.hpp>
#include <ruckig/ruckig.hpp>
#include <ruckig/trajectory.hpp>
#ifdef __GNUC__
#pragma GCC visibility pop
#endif

namespace tesseract::time_parameterization
{
namespace
{
/** @brief Name a Ruckig result */
std::string toString(ruckig::Result result)
{
  switch (result)
  {
    case ruckig::Result::Working:
      return "Working (the segment does not fit in one time step)";
    case ruckig::Result::Finished:
      return "Finished";
    case ruckig::Result::Error:
      return "Error";
    case ruckig::Result::ErrorInvalidInput:
      return "ErrorInvalidInput";
    case ruckig::Result::ErrorTrajectoryDuration:
      return "ErrorTrajectoryDuration";
    case ruckig::Result::ErrorPositionalLimits:
      return "ErrorPositionalLimits";
    case ruckig::Result::ErrorZeroLimits:
      return "ErrorZeroLimits";
    case ruckig::Result::ErrorExecutionTimeCalculation:
      return "ErrorExecutionTimeCalculation";
    case ruckig::Result::ErrorSynchronizationCalculation:
      return "ErrorSynchronizationCalculation";
  }
  return "unknown";
}
}  // namespace

RuckigTrajectorySmoothing::RuckigTrajectorySmoothing(std::string name) : TimeParameterization(std::move(name)) {}

void getNextRuckigInput(ruckig::InputParameter<ruckig::DynamicDOFs>& ruckig_input,
                        InstructionsTrajectory& trajectory,
                        Eigen::Index current_index,
                        Eigen::Index next_index,
                        const Eigen::Ref<const Eigen::VectorXd>& min_velocity,
                        const Eigen::Ref<const Eigen::VectorXd>& max_velocity,
                        const Eigen::Ref<const Eigen::VectorXd>& min_acceleration,
                        const Eigen::Ref<const Eigen::VectorXd>& max_acceleration)
{
  // Set current state
  const auto& current_position = trajectory.getPosition(current_index);
  Eigen::VectorXd& current_velocity = trajectory.getVelocity(current_index);
  Eigen::VectorXd& current_accleration = trajectory.getAcceleration(current_index);

  // clamp due to small numerical errors
  current_velocity = current_velocity.array().min(max_velocity.array()).max(min_velocity.array());
  current_accleration = current_accleration.array().min(max_acceleration.array()).max(min_acceleration.array());

  const Eigen::VectorXd& next_position = trajectory.getPosition(next_index);
  Eigen::VectorXd& next_velocity = trajectory.getVelocity(next_index);
  Eigen::VectorXd& next_accleration = trajectory.getAcceleration(next_index);

  // clamp due to small numerical errors
  next_velocity = next_velocity.array().min(max_velocity.array()).max(min_velocity.array());
  next_accleration = next_accleration.array().min(max_acceleration.array()).max(min_acceleration.array());

  // Update input
  ruckig_input.current_position =
      std::vector<double>(current_position.data(), current_position.data() + current_position.rows());
  ruckig_input.current_velocity =
      std::vector<double>(current_velocity.data(), current_velocity.data() + current_velocity.rows());
  ruckig_input.current_acceleration =
      std::vector<double>(current_accleration.data(), current_accleration.data() + current_accleration.rows());

  ruckig_input.target_position = std::vector<double>(next_position.data(), next_position.data() + next_position.rows());
  ruckig_input.target_velocity = std::vector<double>(next_velocity.data(), next_velocity.data() + next_velocity.rows());
  ruckig_input.target_acceleration =
      std::vector<double>(next_accleration.data(), next_accleration.data() + next_accleration.rows());
}

void initializeRuckigState(ruckig::InputParameter<ruckig::DynamicDOFs>& ruckig_input,
                           ruckig::OutputParameter<ruckig::DynamicDOFs>& ruckig_output,
                           InstructionsTrajectory& trajectory,
                           const Eigen::Ref<const Eigen::VectorXd>& min_velocity,
                           const Eigen::Ref<const Eigen::VectorXd>& max_velocity,
                           const Eigen::Ref<const Eigen::VectorXd>& min_acceleration,
                           const Eigen::Ref<const Eigen::VectorXd>& max_acceleration)
{
  // Set current state
  const Eigen::VectorXd& current_position = trajectory.getPosition(0);
  Eigen::VectorXd& current_velocity = trajectory.getVelocity(0);
  Eigen::VectorXd& current_accleration = trajectory.getAcceleration(0);

  // clamp due to small numerical errors
  current_velocity = current_velocity.array().min(max_velocity.array()).max(min_velocity.array());
  current_accleration = current_accleration.array().min(max_acceleration.array()).max(min_acceleration.array());

  // Intialize Ruckig state
  ruckig_input.current_position =
      std::vector<double>(current_position.data(), current_position.data() + current_position.rows());
  ruckig_input.current_velocity =
      std::vector<double>(current_velocity.data(), current_velocity.data() + current_velocity.rows());
  ruckig_input.current_acceleration =
      std::vector<double>(current_accleration.data(), current_accleration.data() + current_accleration.rows());

  ruckig_output.new_position = ruckig_input.current_position;
  ruckig_output.new_velocity = ruckig_input.current_velocity;
  ruckig_output.new_acceleration = ruckig_input.current_acceleration;
}

bool RuckigTrajectorySmoothing::compute(tesseract::command_language::CompositeInstruction& composite_instruction,
                                        const tesseract::environment::Environment& env,
                                        const tesseract::common::ProfileDictionary& profiles) const
{
  // Smooth a copy, so that the program is unchanged on failure
  tesseract::command_language::CompositeInstruction smoothed{ composite_instruction };
  auto flattened = smoothed.flatten(tesseract::command_language::moveFilter);
  if (flattened.size() < 2)
    return true;

  const tesseract::common::ManipulatorInfo manip_info = composite_instruction.getManipulatorInfo();
  auto jg = env.getJointGroup(manip_info.manipulator);
  tesseract::common::KinematicLimits limits = jg->getLimits();
  Eigen::MatrixX2d velocity_limits{ limits.velocity_limits };
  Eigen::MatrixX2d acceleration_limits{ limits.acceleration_limits };
  Eigen::MatrixX2d jerk_limits{ limits.jerk_limits };

  auto ci_profile = profiles.getProfile<RuckigTrajectorySmoothingCompositeProfile>(
      name_, composite_instruction.getProfile(name_), std::make_shared<RuckigTrajectorySmoothingCompositeProfile>());

  if (!ci_profile)
    throw std::runtime_error("RuckigTrajectorySmoothing: Invalid composite profile");

  // A fraction of 1 or less never reaches the maximum factor, and a maximum of 1 or less runs no pass
  if (!std::isfinite(ci_profile->duration_extension_fraction) || !(ci_profile->duration_extension_fraction > 1))
  {
    TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: duration_extension_fraction must be finite and greater than 1, "
                        "got {}.",
                        ci_profile->duration_extension_fraction);
    return false;
  }

  if (!std::isfinite(ci_profile->max_duration_extension_factor) || !(ci_profile->max_duration_extension_factor > 1))
  {
    TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: max_duration_extension_factor must be finite and greater than 1, "
                        "got {}.",
                        ci_profile->max_duration_extension_factor);
    return false;
  }

  if (ci_profile->override_limits)
  {
    velocity_limits = ci_profile->velocity_limits;
    acceleration_limits = ci_profile->acceleration_limits;
    jerk_limits = ci_profile->jerk_limits;
  }

  if (velocity_limits.rows() != jg->numJoints() || acceleration_limits.rows() != jg->numJoints() ||
      jerk_limits.rows() != jg->numJoints())
  {
    TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: the velocity, acceleration and jerk limits have {}, {} and {} rows "
                        "for a group of {} joints.",
                        velocity_limits.rows(),
                        acceleration_limits.rows(),
                        jerk_limits.rows(),
                        jg->numJoints());
    return false;
  }

  // Ruckig's jerk limit is symmetric: take the tighter side
  const Eigen::VectorXd max_jerk = (-jerk_limits.col(0)).cwiseMin(jerk_limits.col(1));

  // The checks are written as negations, so that NaN fails them
  const std::vector<tesseract::common::JointId>& joint_ids = jg->getJointIds();
  for (Eigen::Index j = 0; j < jg->numJoints(); ++j)
  {
    const std::string& joint = joint_ids[static_cast<std::size_t>(j)].name();
    if (!(velocity_limits(j, 0) < 0) || !(velocity_limits(j, 1) > 0))
    {
      TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: joint '{}' velocity limits [{}, {}] must satisfy lower < 0 < "
                          "upper.",
                          joint,
                          velocity_limits(j, 0),
                          velocity_limits(j, 1));
      return false;
    }

    if (!(acceleration_limits(j, 0) <= 0) || !(acceleration_limits(j, 1) >= 0))
    {
      TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: joint '{}' acceleration limits [{}, {}] must satisfy lower <= 0 "
                          "<= upper.",
                          joint,
                          acceleration_limits(j, 0),
                          acceleration_limits(j, 1));
      return false;
    }

    if (jerk_limits(j, 1) < 0)
    {
      TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: joint '{}' upper jerk limit {} is negative, which means unset. "
                          "Set a jerk limit, or +inf for none.",
                          joint,
                          jerk_limits(j, 1));
      return false;
    }

    if (!(jerk_limits(j, 0) <= 0) || !(jerk_limits(j, 1) >= 0))
    {
      TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: joint '{}' jerk limits [{}, {}] must satisfy lower <= 0 <= "
                          "upper.",
                          joint,
                          jerk_limits(j, 0),
                          jerk_limits(j, 1));
      return false;
    }

    // Without a jerk limit, Ruckig cannot plan these joints and fails the whole segment
    if (std::isinf(max_jerk(j)))
    {
      if (acceleration_limits(j, 0) == 0 || acceleration_limits(j, 1) == 0)
      {
        TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: joint '{}' has a zero acceleration limit and no jerk limit.",
                            joint);
        return false;
      }

      if (!acceleration_limits.row(j).allFinite() && !velocity_limits.row(j).allFinite())
      {
        TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: joint '{}' has an infinite velocity limit, an infinite "
                            "acceleration limit and no jerk limit.",
                            joint);
        return false;
      }
    }
  }

  // Ruckig indexes every waypoint state by the group's joints
  for (std::size_t i = 0; i < flattened.size(); ++i)
  {
    const auto& swp = flattened[i]
                          .get()
                          .as<tesseract::command_language::MoveInstructionPoly>()
                          .getWaypoint()
                          .as<tesseract::command_language::StateWaypointPoly>();
    if (swp.getPosition().size() != jg->numJoints() || swp.getVelocity().size() != jg->numJoints() ||
        swp.getAcceleration().size() != jg->numJoints())
    {
      TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: waypoint {} has {} positions, {} velocities and {} "
                          "accelerations for a group of {} joints.",
                          i,
                          swp.getPosition().size(),
                          swp.getVelocity().size(),
                          swp.getAcceleration().size(),
                          jg->numJoints());
      return false;
    }

    // Waypoints without joint ids are taken to be in the group's order
    if (!swp.getJointIds().empty() && swp.getJointIds() != joint_ids)
    {
      TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: waypoint {} joint ids differ from group '{}' in name or order.",
                          i,
                          manip_info.manipulator);
      return false;
    }
  }

  InstructionsTrajectory trajectory(flattened);
  if (!trajectory.isTimeStrictlyIncreasing())
  {
    TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: waypoint times must be strictly increasing.");
    return false;
  }

  // Create input parameters
  const auto dof = static_cast<std::size_t>(jg->numJoints());
  const auto num_waypoints = flattened.size();
  ruckig::InputParameter<ruckig::DynamicDOFs> ruckig_input{ dof };
  ruckig::OutputParameter<ruckig::DynamicDOFs> ruckig_output{ dof };

  const Eigen::VectorXd min_scaled_velocity =
      velocity_limits.col(0);  // (max_velocity.array() * max_velocity_scaling_factors.array()).transpose();
  const Eigen::VectorXd max_scaled_velocity =
      velocity_limits.col(1);  // (max_velocity.array() * max_velocity_scaling_factors.array()).transpose();
  ruckig_input.min_velocity =
      std::vector<double>(min_scaled_velocity.data(), min_scaled_velocity.data() + min_scaled_velocity.rows());
  ruckig_input.max_velocity =
      std::vector<double>(max_scaled_velocity.data(), max_scaled_velocity.data() + max_scaled_velocity.rows());

  const Eigen::VectorXd min_scaled_acceleration =
      acceleration_limits.col(0);  // max_acceleration.array() * max_acceleration_scaling_factors.array();
  const Eigen::VectorXd max_scaled_acceleration =
      acceleration_limits.col(1);  // max_acceleration.array() * max_acceleration_scaling_factors.array();
  ruckig_input.min_acceleration = std::vector<double>(min_scaled_acceleration.data(),
                                                      min_scaled_acceleration.data() + min_scaled_acceleration.rows());

  ruckig_input.max_acceleration = std::vector<double>(max_scaled_acceleration.data(),
                                                      max_scaled_acceleration.data() + max_scaled_acceleration.rows());

  ruckig_input.max_jerk = std::vector<double>(max_jerk.data(), max_jerk.data() + max_jerk.rows());

  // Get origina data
  std::vector<Eigen::VectorXd> original_velocities;
  std::vector<Eigen::VectorXd> original_accelerations;
  Eigen::VectorXd original_duration_from_previous;

  original_velocities.reserve(num_waypoints);
  original_accelerations.reserve(num_waypoints);
  original_duration_from_previous.resize(static_cast<Eigen::Index>(num_waypoints));

  original_velocities.push_back(trajectory.getVelocity(0));
  original_accelerations.push_back(trajectory.getAcceleration(0));
  // Durations are measured from the first waypoint's time, which stays fixed
  const double start_time = trajectory.getTimeFromStart(0);
  original_duration_from_previous[0] = 0;
  double previous_time = start_time;
  for (Eigen::Index i = 1; i < static_cast<Eigen::Index>(num_waypoints); ++i)
  {
    original_velocities.push_back(trajectory.getVelocity(i));
    original_accelerations.push_back(trajectory.getAcceleration(i));
    const double current_time = trajectory.getTimeFromStart(i);
    original_duration_from_previous(i) = current_time - previous_time;
    previous_time = current_time;
  }

  // Initialize Ruckig
  double timestep = original_duration_from_previous.sum() / static_cast<double>(num_waypoints - 1);
  auto ruckig_ptr = std::make_unique<ruckig::Ruckig<ruckig::DynamicDOFs> >(dof, timestep);
  initializeRuckigState(ruckig_input,
                        ruckig_output,
                        trajectory,
                        min_scaled_velocity,
                        max_scaled_velocity,
                        min_scaled_acceleration,
                        max_scaled_acceleration);

  // Smooth trajectory
  ruckig::Result ruckig_result{};
  Eigen::Index failed_segment{ 0 };
  double failed_duration_extension_factor{ 1 };
  double duration_extension_factor{ 1 };
  bool smoothing_complete{ false };
  while ((duration_extension_factor < ci_profile->max_duration_extension_factor) && !smoothing_complete)
  {
    for (Eigen::Index waypoint_idx = 0; waypoint_idx < static_cast<Eigen::Index>(num_waypoints) - 1; ++waypoint_idx)
    {
      // Get Next Input
      getNextRuckigInput(ruckig_input,
                         trajectory,
                         waypoint_idx,
                         waypoint_idx + 1,
                         min_scaled_velocity,
                         max_scaled_velocity,
                         min_scaled_acceleration,
                         max_scaled_acceleration);

      // Run Ruckig
      ruckig_result = ruckig_ptr->update(ruckig_input, ruckig_output);

      if ((waypoint_idx == static_cast<Eigen::Index>(num_waypoints) - 2) && ruckig_result == ruckig::Result::Finished)
      {
        smoothing_complete = true;
        break;
      }

      // Extend the trajectory duration if Ruckig could not reach the waypoint successfully
      if (ruckig_result != ruckig::Result::Finished)
      {
        failed_segment = waypoint_idx;
        failed_duration_extension_factor = duration_extension_factor;
        duration_extension_factor *= ci_profile->duration_extension_fraction;
        Eigen::VectorXd new_duration_from_previous = original_duration_from_previous;

        double time_from_start = start_time;
        for (Eigen::Index time_stretch_idx = 1; time_stretch_idx < static_cast<Eigen::Index>(num_waypoints);
             ++time_stretch_idx)
        {
          assert(time_stretch_idx < original_duration_from_previous.rows());
          const double duration_from_previous =
              duration_extension_factor * original_duration_from_previous(time_stretch_idx);
          new_duration_from_previous(time_stretch_idx) = duration_from_previous;
          time_from_start += duration_from_previous;

          // re-calculate waypoint velocity and acceleration
          timestep = new_duration_from_previous.sum() / static_cast<double>(new_duration_from_previous.rows() - 1);
          Eigen::VectorXd new_velocity =
              (1 / duration_extension_factor) * original_velocities[static_cast<std::size_t>(time_stretch_idx)];
          Eigen::VectorXd new_acceleration = (new_velocity - trajectory.getVelocity(time_stretch_idx - 1)) / timestep;
          trajectory.setData(time_stretch_idx, new_velocity, new_acceleration, time_from_start);
        }
        ruckig_ptr = std::make_unique<ruckig::Ruckig<ruckig::DynamicDOFs> >(dof, timestep);
        initializeRuckigState(ruckig_input,
                              ruckig_output,
                              trajectory,
                              min_scaled_velocity,
                              max_scaled_velocity,
                              min_scaled_acceleration,
                              max_scaled_acceleration);

        // Begin the while() loop again
        break;
      }
    }
  }

  if (ruckig_result != ruckig::Result::Finished)
  {
    TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: segment from waypoint {} to {} failed with Ruckig result {} ({}) "
                        "at duration extension factor {}.",
                        failed_segment,
                        failed_segment + 1,
                        toString(ruckig_result),
                        static_cast<int>(ruckig_result),
                        failed_duration_extension_factor);
    return false;
  }

  // Write the smoothed states into the program's own instructions
  InstructionsTrajectory result(composite_instruction.flatten(tesseract::command_language::moveFilter));
  for (Eigen::Index i = 0; i < trajectory.size(); ++i)
    result.setData(i, trajectory.getVelocity(i), trajectory.getAcceleration(i), trajectory.getTimeFromStart(i));

  return true;
}
}  // namespace tesseract::time_parameterization
