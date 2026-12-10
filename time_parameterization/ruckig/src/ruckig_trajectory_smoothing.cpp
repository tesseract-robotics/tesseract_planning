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
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/ruckig/ruckig_trajectory_smoothing.h>
#include <tesseract/time_parameterization/ruckig/ruckig_trajectory_smoothing_profiles.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/poly/instruction_poly.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/common/kinematic_limits.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/environment/environment.h>
#include <tesseract/scene_graph/joint.h>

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
#include <iterator>
#include <limits>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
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
/** @brief Ruckig fails a trajectory longer than this, its numerical limit, with ErrorTrajectoryDuration */
constexpr double MAX_RUCKIG_DURATION = 7.6e3;

/** @brief The tolerance with which Ruckig counts a position as reached (its Profile::p_precision, which is private) */
constexpr double POSITION_PRECISION = 1e-8;

/** @brief Name a Ruckig result */
std::string toString(ruckig::Result result)
{
  switch (result)
  {
    case ruckig::Result::Working:
      return "Working";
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

/** @brief The factors the velocity, acceleration and jerk limits of one segment are scaled by */
struct ScalingFactors
{
  double velocity;
  double acceleration;
  double jerk;
};

/**
 * @brief Check that each factor is greater than 0 and at most 1, logging an error otherwise
 * @param source Returns the description of where the factors come from, the subject of the error message. Called only
 * on an error.
 */
template <typename Source>
bool checkFactors(const ScalingFactors& factors, const Source& source)
{
  // The checks are written as negations, so that NaN fails them
  for (const auto& [field, factor] :
       { std::pair<const char*, double>{ "max_velocity_scaling_factor", factors.velocity },
         std::pair<const char*, double>{ "max_acceleration_scaling_factor", factors.acceleration },
         std::pair<const char*, double>{ "max_jerk_scaling_factor", factors.jerk } })
  {
    if (!(factor > 0) || !(factor <= 1))
    {
      TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: {} has {} {}, which must be greater than 0 and at most 1.",
                          source(),
                          field,
                          factor);
      return false;
    }
  }
  return true;
}

/** @brief Instructions to insert before an instruction, by the address of that instruction */
using Insertions = std::unordered_map<const tesseract::command_language::InstructionPoly*,
                                      std::vector<tesseract::command_language::InstructionPoly>>;

/** @brief Move each list of instructions in front of the instruction it is keyed by, at any depth of the composite */
void insertBefore(tesseract::command_language::CompositeInstruction& composite, Insertions& inserted)
{
  // Each element is looked up at its own address before the vector holding it is replaced
  std::vector<tesseract::command_language::InstructionPoly> rebuilt;
  rebuilt.reserve(composite.size());
  for (auto& instruction : composite)
  {
    if (instruction.isCompositeInstruction())
      insertBefore(instruction.as<tesseract::command_language::CompositeInstruction>(), inserted);
    auto before = inserted.find(&instruction);
    if (before != inserted.end())
      std::move(before->second.begin(), before->second.end(), std::back_inserter(rebuilt));
    rebuilt.push_back(std::move(instruction));
  }
  composite.setInstructions(std::move(rebuilt));
}
}  // namespace

RuckigTrajectorySmoothing::RuckigTrajectorySmoothing(std::string name) : TimeParameterization(std::move(name)) {}

bool RuckigTrajectorySmoothing::compute(tesseract::command_language::CompositeInstruction& composite_instruction,
                                        const tesseract::environment::Environment& env,
                                        const tesseract::common::ProfileDictionary& profiles) const
{
  // Nothing is written to the program until smoothing has succeeded, so that it is unchanged on failure
  auto flattened = composite_instruction.flatten(tesseract::command_language::moveFilter);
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

  // A fraction of 1 or less never reaches the maximum factor. A maximum of 1 checks the program without stretching it.
  if (!std::isfinite(ci_profile->duration_extension_fraction) || !(ci_profile->duration_extension_fraction > 1))
  {
    TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: duration_extension_fraction must be finite and greater than 1, "
                        "got {}.",
                        ci_profile->duration_extension_fraction);
    return false;
  }

  if (!std::isfinite(ci_profile->max_duration_extension_factor) || !(ci_profile->max_duration_extension_factor >= 1))
  {
    TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: max_duration_extension_factor must be finite and at least 1, got "
                        "{}.",
                        ci_profile->max_duration_extension_factor);
    return false;
  }

  const ScalingFactors composite_scaling{ ci_profile->max_velocity_scaling_factor,
                                          ci_profile->max_acceleration_scaling_factor,
                                          ci_profile->max_jerk_scaling_factor };
  if (!checkFactors(composite_scaling, [] { return "composite profile"; }))
    return false;

  // The check is written as a negation, so that NaN fails it
  if (!(ci_profile->upsample_dt >= 0) || !std::isfinite(ci_profile->upsample_dt))
  {
    TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: upsample_dt must be finite and not negative, got {}.",
                        ci_profile->upsample_dt);
    return false;
  }
  const bool write_samples = ci_profile->upsample_dt > 0;

  // Entry i holds the factors of the segment into waypoint i + 1: those of the move profile its move selects, or the
  // composite profile's where it selects none. The first move ends no segment, but its profile is validated too.
  std::vector<ScalingFactors> segment_scaling(flattened.size() - 1, composite_scaling);
  for (std::size_t i = 0; i < flattened.size(); ++i)
  {
    const std::string& profile_name =
        flattened[i].get().as<tesseract::command_language::MoveInstructionPoly>().getProfile(name_);
    const auto move_profile = profiles.getProfile<RuckigTrajectorySmoothingMoveProfile>(name_, profile_name);
    if (!move_profile)
      continue;

    const ScalingFactors move_scaling{ move_profile->max_velocity_scaling_factor,
                                       move_profile->max_acceleration_scaling_factor,
                                       move_profile->max_jerk_scaling_factor };
    if (!checkFactors(move_scaling,
                      [&] { return "move profile '" + profile_name + "' of waypoint " + std::to_string(i); }))
      return false;

    if (i > 0)
      segment_scaling[i - 1] = move_scaling;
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

  // Position limits of the joints that have them, which Ruckig Community does not enforce. A continuous joint has none.
  // They are checked only when upsample_dt > 0, for every segment, also one too short to get samples.
  Eigen::VectorXd lower_position = Eigen::VectorXd::Constant(jg->numJoints(), -std::numeric_limits<double>::infinity());
  Eigen::VectorXd upper_position = Eigen::VectorXd::Constant(jg->numJoints(), std::numeric_limits<double>::infinity());
  if (write_samples)
  {
    for (Eigen::Index j = 0; j < jg->numJoints(); ++j)
    {
      if (env.getJoint(joint_ids[static_cast<std::size_t>(j)])->type == tesseract::scene_graph::JointType::CONTINUOUS)
        continue;

      lower_position(j) = limits.joint_limits(j, 0);
      upper_position(j) = limits.joint_limits(j, 1);
    }
  }
  auto beyondPositionLimits = [&lower_position, &upper_position](Eigen::Index j, double min, double max) {
    return min < lower_position(j) - POSITION_PRECISION || max > upper_position(j) + POSITION_PRECISION;
  };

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

    // Ruckig rejects NaN states as invalid input, which other states give too and stretching can fix
    if (!swp.getPosition().allFinite() || !swp.getVelocity().allFinite() || !swp.getAcceleration().allFinite())
    {
      TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: waypoint {} has a position, velocity or acceleration that is not "
                          "finite.",
                          i);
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

    // No stretching moves a waypoint, so one beyond the limits cannot be written
    for (Eigen::Index j = 0; j < jg->numJoints(); ++j)
    {
      const double position = swp.getPosition()(j);
      if (beyondPositionLimits(j, position, position))
      {
        TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: waypoint {} has joint {} at {}, beyond its position limits "
                            "[{}, {}].",
                            i,
                            joint_ids[static_cast<std::size_t>(j)].name(),
                            position,
                            lower_position(j),
                            upper_position(j));
        return false;
      }
    }
  }

  InstructionsTrajectory trajectory(flattened);
  if (!trajectory.isTimeStrictlyIncreasing())
  {
    TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: waypoint times must be strictly increasing.");
    return false;
  }

  // Increasing times leave only the first and the last to be infinite
  if (!std::isfinite(trajectory.getTimeFromStart(0)) ||
      !std::isfinite(trajectory.getTimeFromStart(trajectory.size() - 1)))
  {
    TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: waypoint times must be finite.");
    return false;
  }

  // Create input parameters
  const Eigen::Index n_dof = jg->numJoints();
  const auto dof = static_cast<std::size_t>(n_dof);
  ruckig::InputParameter<ruckig::DynamicDOFs> ruckig_input{ dof };
  ruckig::Ruckig<ruckig::DynamicDOFs> otg{ dof };
  ruckig::Trajectory<ruckig::DynamicDOFs> ruckig_trajectory{ dof };

  // Ruckig plans each segment with the limits in use scaled by that segment's factors, which this loads into its input
  auto& min_velocity = ruckig_input.min_velocity.emplace(dof);
  auto& min_acceleration = ruckig_input.min_acceleration.emplace(dof);
  auto loadLimits = [&](const ScalingFactors& scaling) {
    Eigen::Map<Eigen::VectorXd>(min_velocity.data(), n_dof) = scaling.velocity * velocity_limits.col(0);
    Eigen::Map<Eigen::VectorXd>(ruckig_input.max_velocity.data(), n_dof) = scaling.velocity * velocity_limits.col(1);
    Eigen::Map<Eigen::VectorXd>(min_acceleration.data(), n_dof) = scaling.acceleration * acceleration_limits.col(0);
    Eigen::Map<Eigen::VectorXd>(ruckig_input.max_acceleration.data(), n_dof) =
        scaling.acceleration * acceleration_limits.col(1);
    Eigen::Map<Eigen::VectorXd>(ruckig_input.max_jerk.data(), n_dof) = scaling.jerk * max_jerk;
  };

  // The original states, one column per waypoint, clamped into the unscaled limits against rounding errors. A state
  // above a scaled limit is left for the stretch to scale down.
  const auto n = static_cast<Eigen::Index>(flattened.size());
  Eigen::MatrixXd velocities(n_dof, n);
  Eigen::MatrixXd accelerations(n_dof, n);
  Eigen::VectorXd original_times(n);
  for (Eigen::Index k = 0; k < n; ++k)
  {
    velocities.col(k) =
        trajectory.getVelocity(k).array().min(velocity_limits.col(1).array()).max(velocity_limits.col(0).array());
    accelerations.col(k) = trajectory.getAcceleration(k)
                               .array()
                               .min(acceleration_limits.col(1).array())
                               .max(acceleration_limits.col(0).array());
    original_times(k) = trajectory.getTimeFromStart(k);
  }

  // Each segment has its own duration extension factor. A waypoint takes the larger factor of its two segments, and
  // its state is scaled as a time scaling by that factor scales it: velocity by 1 / f, acceleration by 1 / f^2.
  Eigen::VectorXd factors = Eigen::VectorXd::Ones(n - 1);
  auto waypointFactor = [&factors, n](Eigen::Index k) {
    return std::max(k > 0 ? factors(k - 1) : 1.0, k < n - 1 ? factors(k) : 1.0);
  };

  Eigen::VectorXd times = original_times;

  // A segment is checked again whenever its duration or the factor of either waypoint has changed since it last
  // passed, so that every segment of the result has passed with exactly its own states and duration
  struct Checked
  {
    double duration{ -1 };
    double start_factor{ -1 };
    double end_factor{ -1 };
  };
  std::vector<Checked> passed(static_cast<std::size_t>(n - 1));

  // Each segment is split into the fewest equal parts at most upsample_dt long, counted in double since the quotient
  // can be past any integer
  auto countParts = [upsample_dt = ci_profile->upsample_dt](double duration) {
    return static_cast<std::size_t>(std::min(std::max(std::ceil(duration / upsample_dt), 1.0), std::ldexp(1.0, 52)));
  };

  // The trajectory of the last passing check of each segment that is split, which its samples are taken from
  std::vector<std::optional<ruckig::Trajectory<ruckig::DynamicDOFs>>> checked(
      write_samples ? static_cast<std::size_t>(n - 1) : 0);

  std::vector<Eigen::Index> failed;
  while (true)
  {
    failed.clear();
    for (Eigen::Index i = 0; i < n - 1; ++i)
    {
      const double segment_duration = times(i + 1) - times(i);
      const double start_factor = waypointFactor(i);
      const double end_factor = waypointFactor(i + 1);
      Checked& last = passed[static_cast<std::size_t>(i)];
      if (last.duration == segment_duration && last.start_factor == start_factor && last.end_factor == end_factor)
        continue;

      // No Ruckig trajectory of this duration exists to sample, and stretching only lengthens it
      if (write_samples && segment_duration > MAX_RUCKIG_DURATION)
      {
        TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: segment from waypoint {} to {} is {} s long, which is more "
                            "than Ruckig's limit of {} s, so Ruckig cannot plan a trajectory of that duration to check "
                            "or sample.",
                            i,
                            i + 1,
                            segment_duration,
                            MAX_RUCKIG_DURATION);
        return false;
      }

      loadLimits(segment_scaling[static_cast<std::size_t>(i)]);
      Eigen::Map<Eigen::VectorXd>(ruckig_input.current_position.data(), n_dof) = trajectory.getPosition(i);
      Eigen::Map<Eigen::VectorXd>(ruckig_input.current_velocity.data(), n_dof) = velocities.col(i) / start_factor;
      Eigen::Map<Eigen::VectorXd>(ruckig_input.current_acceleration.data(), n_dof) =
          accelerations.col(i) / (start_factor * start_factor);
      Eigen::Map<Eigen::VectorXd>(ruckig_input.target_position.data(), n_dof) = trajectory.getPosition(i + 1);
      Eigen::Map<Eigen::VectorXd>(ruckig_input.target_velocity.data(), n_dof) = velocities.col(i + 1) / end_factor;
      Eigen::Map<Eigen::VectorXd>(ruckig_input.target_acceleration.data(), n_dof) =
          accelerations.col(i + 1) / (end_factor * end_factor);

      // The segment fits if Ruckig can reach the next waypoint in the segment's own duration. Given that duration
      // as its minimum, Ruckig returns it exactly when it can, and a longer one when it cannot. Ruckig checks only
      // the target state against the limits and brakes through them from a current state beyond them, so the
      // current state is checked here, which also covers the first waypoint.
      // A segment longer than Ruckig's limit passes when its time-optimal trajectory fits, which leaves blocked
      // intervals beyond that limit unchecked
      ruckig_input.minimum_duration =
          segment_duration <= MAX_RUCKIG_DURATION ? std::optional<double>(segment_duration) : std::nullopt;
      const ruckig::Result ruckig_result = otg.validate_input<false>(ruckig_input, true, true) ?
                                               otg.calculate(ruckig_input, ruckig_trajectory) :
                                               ruckig::Result::ErrorInvalidInput;
      const bool fits_duration =
          ruckig_result == ruckig::Result::Working && ruckig_trajectory.get_duration() <= segment_duration;

      // Ruckig Community has no position limits, so when writing, the trajectory's extrema are checked against them
      // too. Stretching lowers the boundary velocities, which usually shortens the braking distance.
      Eigen::Index leaving_joint = -1;
      if (fits_duration && write_samples)
      {
        const auto extrema = ruckig_trajectory.get_position_extrema();
        for (Eigen::Index j = 0; j < n_dof; ++j)
        {
          const auto& extremum = extrema[static_cast<std::size_t>(j)];
          if (beyondPositionLimits(j, extremum.min, extremum.max))
          {
            leaving_joint = j;
            break;
          }
        }
      }

      if (fits_duration && leaving_joint < 0)
      {
        last = { segment_duration, start_factor, end_factor };
        if (write_samples && countParts(segment_duration) > 1)
          checked[static_cast<std::size_t>(i)] = ruckig_trajectory;
        continue;
      }

      // A longer duration only takes Ruckig further past its numerical limit
      if (ruckig_result == ruckig::Result::ErrorTrajectoryDuration)
      {
        TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: segment from waypoint {} to {} (waypoint factors {} and {}) "
                            "failed with Ruckig result {} ({}) at duration extension factor {}, which stretching "
                            "cannot fix.",
                            i,
                            i + 1,
                            start_factor,
                            end_factor,
                            toString(ruckig_result),
                            static_cast<int>(ruckig_result),
                            factors(i));
        return false;
      }

      if (factors(i) >= ci_profile->max_duration_extension_factor)
      {
        if (leaving_joint >= 0)
          TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: segment from waypoint {} to {} (waypoint factors {} and "
                              "{}) leaves joint {}'s position limits [{}, {}] at the maximum duration extension "
                              "factor {}.",
                              i,
                              i + 1,
                              start_factor,
                              end_factor,
                              joint_ids[static_cast<std::size_t>(leaving_joint)].name(),
                              lower_position(leaving_joint),
                              upper_position(leaving_joint),
                              factors(i));
        else if (ruckig_result == ruckig::Result::Working)
          TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: segment from waypoint {} to {} (waypoint factors {} and "
                              "{}) needs {} s but has {} s at the maximum duration extension factor {}.",
                              i,
                              i + 1,
                              start_factor,
                              end_factor,
                              ruckig_trajectory.get_duration(),
                              segment_duration,
                              factors(i));
        else
          TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: segment from waypoint {} to {} (waypoint factors {} and "
                              "{}) failed with Ruckig result {} ({}) at the maximum duration extension factor {}.",
                              i,
                              i + 1,
                              start_factor,
                              end_factor,
                              toString(ruckig_result),
                              static_cast<int>(ruckig_result),
                              factors(i));
        return false;
      }
      failed.push_back(i);
    }

    if (failed.empty())
      break;

    // Stretch every failed segment, up to the maximum factor, which is tried too
    for (const Eigen::Index i : failed)
      factors(i) =
          std::min(factors(i) * ci_profile->duration_extension_fraction, ci_profile->max_duration_extension_factor);

    // A segment stretched by f moves every later waypoint by (f - 1) times the segment's duration. Unstretched times
    // are kept exactly.
    double shift{ 0 };
    for (Eigen::Index k = 1; k < n; ++k)
    {
      shift += (factors(k - 1) - 1) * (original_times(k) - original_times(k - 1));
      times(k) = original_times(k) + shift;
    }
  }

  // Each waypoint inserted is a copy of the move it precedes, on the trajectory of the segment's last passing check
  Insertions inserted;
  if (write_samples)
  {
    // Ruckig keeps the states within its precision of the segment's limits. The clamp removes the rounding.
    auto map = [n_dof](const std::vector<double>& v) { return Eigen::Map<const Eigen::VectorXd>(v.data(), n_dof); };
    auto clamp = [&map](const std::vector<double>& v,
                        const Eigen::Ref<const Eigen::VectorXd>& lower,
                        const Eigen::Ref<const Eigen::VectorXd>& upper) {
      return Eigen::VectorXd(map(v).cwiseMin(upper).cwiseMax(lower));
    };
    std::vector<double> sample_position(dof), sample_velocity(dof), sample_acceleration(dof);
    for (Eigen::Index i = 0; i < n - 1; ++i)
    {
      const double duration = times(i + 1) - times(i);
      const std::size_t num_parts = countParts(duration);
      if (num_parts < 2)
        continue;

      // Times start + k * part increase only if a part is longer than their rounding, at the endpoint farther from zero
      const double far = std::abs(times(i)) > std::abs(times(i + 1)) ? times(i) : times(i + 1);
      const double part = duration / static_cast<double>(num_parts);
      if (!(part >
            4.0 * std::abs(std::nextafter(far, std::copysign(std::numeric_limits<double>::infinity(), far)) - far)))
      {
        TESSERACT_LOG_ERROR("RuckigTrajectorySmoothing: samples inserted from waypoint {} to {} would be {} apart in "
                            "time, which cannot be timed apart near {}",
                            i,
                            i + 1,
                            part,
                            far);
        return false;
      }

      // The clamp reads the limits the segment was planned with from Ruckig's input
      loadLimits(segment_scaling[static_cast<std::size_t>(i)]);

      const ruckig::Trajectory<ruckig::DynamicDOFs>& segment = *checked[static_cast<std::size_t>(i)];
      const tesseract::command_language::InstructionPoly& next = flattened[static_cast<std::size_t>(i + 1)].get();
      const boost::uuids::uuid next_uuid = next.as<tesseract::command_language::MoveInstructionPoly>().getUUID();
      std::vector<tesseract::command_language::InstructionPoly>& before_next = inserted[&next];
      before_next.reserve(num_parts - 1);
      for (std::size_t s = 1; s < num_parts; ++s)
      {
        const double offset = static_cast<double>(s) * part;
        segment.at_time(offset, sample_position, sample_velocity, sample_acceleration);

        tesseract::command_language::InstructionPoly copy(next);
        auto& move = copy.as<tesseract::command_language::MoveInstructionPoly>();
        move.regenerateUUID();
        if (move.getParentUUID().is_nil())
          move.setParentUUID(next_uuid);
        auto& swp = move.getWaypoint().as<tesseract::command_language::StateWaypointPoly>();
        swp.setPosition(clamp(sample_position, lower_position, upper_position));
        swp.setVelocity(clamp(sample_velocity, map(min_velocity), map(ruckig_input.max_velocity)));
        swp.setAcceleration(clamp(sample_acceleration, map(min_acceleration), map(ruckig_input.max_acceleration)));
        swp.setEffort(Eigen::VectorXd());
        swp.setTime(times(i) + offset);
        before_next.push_back(std::move(copy));
      }
    }
  }

  // Write the smoothed states into the program
  for (Eigen::Index k = 0; k < n; ++k)
  {
    const double factor = waypointFactor(k);
    trajectory.setData(k, velocities.col(k) / factor, accelerations.col(k) / (factor * factor), times(k));
  }

  if (!inserted.empty())
    insertBefore(composite_instruction, inserted);

  return true;
}
}  // namespace tesseract::time_parameterization
