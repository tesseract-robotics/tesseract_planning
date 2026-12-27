/**
 * @file contant_tcp_speed_parameterization.cpp
 * @brief Constant Tool Center Point (TCP) speed time parameterization
 *
 * @copyright Copyright (c) 2025, Southwest Research Institute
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
#include <tesseract/time_parameterization/kdl/constant_tcp_speed_parameterization.h>
#include <tesseract/time_parameterization/kdl/constant_tcp_speed_parameterization_profiles.h>
#include <tesseract/time_parameterization/kdl/relative_tcp_kinematics.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>

// Tesseract SDK
#include <tesseract/common/logging.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/kdl/kdl_utils.h>
#include <tesseract/environment/environment.h>
#include <tesseract/command_language/composite_instruction.h>

// KDL SDK
#include <kdl/path_line.hpp>
#include <kdl/path_composite.hpp>
#include <kdl/rotational_interpolation_sa.hpp>
#include <kdl/velocityprofile_trap.hpp>
#include <kdl/velocityprofile_traphalf.hpp>
#include <kdl/utilities/error.h>

// Eigen SDK
#include <Eigen/Geometry>

// Standard
#include <algorithm>
#include <cmath>
#include <limits>

namespace tesseract::time_parameterization
{
namespace
{
/** @brief Joint step below which a segment repeats its waypoint [rad, m]: far below any controller resolution */
constexpr double MIN_JOINT_STEP = 1e-9;

/** @brief Path length below which the TCP does not move [m]: the rounding of forward kinematics at a few meters reach
 */
constexpr double MIN_SEGMENT_LENGTH = 1e-12;

/** @brief Agreement of the two evaluations of the profile duration [s], within one microsecond */
[[maybe_unused]] constexpr double PROFILE_TIME_TOL = 1e-6;

/** @brief A speed or acceleration limit cannot define a finite, positive profile */
class InvalidTCPLimitError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

void checkPositiveFinite(double value, const char* field)
{
  if (!std::isfinite(value) || value <= 0.0)
    throw InvalidTCPLimitError(std::string("ConstantTCPSpeedParameterization: ") + field +
                               " must be finite and greater than zero");
}

/** @brief The joints move over a segment while the TCP does not, so there is no TCP path length to time it with */
class StationaryTCPSegmentError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/**
 * @brief Derivative dq/ds of the piecewise linear joint path with respect to the TCP path length, per segment
 * @details A segment that repeats its waypoint takes the derivative of the segment before it, or of the first moving
 * segment if there is none before it. All derivatives are zero if no segment moves.
 * @param trajectory The joint waypoints
 * @param lengths The TCP path length of each segment, where segment i joins waypoints i and i + 1
 * @throws StationaryTCPSegmentError If the joints move over a segment and the TCP does not
 */
std::vector<Eigen::VectorXd> computeJointPathDerivatives(const InstructionsTrajectory& trajectory,
                                                         const std::vector<double>& lengths)
{
  std::vector<Eigen::VectorXd> derivatives(lengths.size(), Eigen::VectorXd::Zero(trajectory.dof()));
  bool has_moved = false;
  for (std::size_t i = 0; i < lengths.size(); ++i)
  {
    const auto start = static_cast<Eigen::Index>(i);
    const Eigen::VectorXd step = trajectory.getPosition(start + 1) - trajectory.getPosition(start);
    if (step.norm() < MIN_JOINT_STEP)
    {
      if (has_moved)
        derivatives[i] = derivatives[i - 1];
      continue;
    }

    if (lengths[i] < MIN_SEGMENT_LENGTH)
      throw StationaryTCPSegmentError("ConstantTCPSpeedParameterization: the joints move between waypoints " +
                                      std::to_string(i) + " and " + std::to_string(i + 1) +
                                      " but the TCP does not move relative to the working frame");

    derivatives[i] = step / lengths[i];
    if (!has_moved)
      std::fill_n(derivatives.begin(), i, derivatives[i]);
    has_moved = true;
  }
  return derivatives;
}
}  // namespace

/**
 * @brief Returns the time at which path distance s is reached.
 * Works for trapezoidal and triangular profiles.
 */
double timeAtDistance(double s, double s_total, double max_vel, double max_acc)
{
  const double v_peak = std::min(max_vel, std::sqrt(max_acc * s_total));
  const double t_acc = v_peak / max_acc;
  const double s_acc = 0.5 * max_acc * t_acc * t_acc;
  const double s_flat = std::max(0.0, s_total - 2.0 * s_acc);
  const double t_flat = s_flat / v_peak;
  const double t_tot = 2.0 * t_acc + t_flat;

  s = std::clamp(s, 0.0, s_total);

  // Acceleration segment
  if (s <= s_acc)
    return std::sqrt(2.0 * s / max_acc);

  // Flat, constant max velocity segment
  if (s <= s_acc + s_flat)
    return t_acc + (s - s_acc) / v_peak;

  // Deceleration segment
  return t_tot - std::sqrt(std::max(0.0, 2.0 * (s_total - s) / max_acc));
}

ConstantTCPSpeedParameterization::ConstantTCPSpeedParameterization(std::string name)
  : TimeParameterization(std::move(name))
{
}

bool ConstantTCPSpeedParameterization::compute(tesseract::command_language::CompositeInstruction& composite_instruction,
                                               const tesseract::environment::Environment& env,
                                               const tesseract::common::ProfileDictionary& profiles) const
{
  auto flattened = composite_instruction.flatten(tesseract::command_language::moveFilter);
  if (flattened.empty())
    return true;

  const tesseract::common::ManipulatorInfo manip_info = composite_instruction.getManipulatorInfo();
  Eigen::Isometry3d tcp_offset = env.findTCPOffset(manip_info);
  auto jg = env.getJointGroup(manip_info.manipulator);

  auto ci_profile = profiles.getProfile<ConstantTCPSpeedParameterizationCompositeProfile>(
      name_,
      composite_instruction.getProfile(name_),
      std::make_shared<ConstantTCPSpeedParameterizationCompositeProfile>());

  // Check profile
  if (!ci_profile)
    throw std::runtime_error("ConstantTCPSpeedParameterization: Invalid composite profile");

  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (!((ci_profile->max_velocity_scaling_factor > 0.0) && (ci_profile->max_velocity_scaling_factor <= 1.0)))
    throw InvalidTCPLimitError("ConstantTCPSpeedParameterization: velocity scale factor must be in (0, 1]");

  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (!((ci_profile->max_acceleration_scaling_factor > 0.0) && (ci_profile->max_acceleration_scaling_factor <= 1.0)))
    throw InvalidTCPLimitError("ConstantTCPSpeedParameterization: acceleration scale factor must be in (0, 1]");

  // Compute
  const double max_translational_vel = ci_profile->max_velocity_scaling_factor * ci_profile->max_translational_velocity;
  const double max_translational_acc =
      ci_profile->max_acceleration_scaling_factor * ci_profile->max_translational_acceleration;
  const double max_rotational_vel = ci_profile->max_velocity_scaling_factor * ci_profile->max_rotational_velocity;
  const double max_rotational_acc =
      ci_profile->max_acceleration_scaling_factor * ci_profile->max_rotational_acceleration;
  checkPositiveFinite(max_translational_vel, "scaled max_translational_velocity");
  checkPositiveFinite(max_rotational_vel, "scaled max_rotational_velocity");
  checkPositiveFinite(max_translational_acc, "scaled max_translational_acceleration");
  checkPositiveFinite(max_rotational_acc, "scaled max_rotational_acceleration");

  // Path_Line measures each segment as max(distance, radius * angle). At path speed v its duration is then
  // max(distance / v, angle / omega), so both speed limits hold and the slower component sets the pace.
  const double eq_radius = max_translational_vel / max_rotational_vel;
  checkPositiveFinite(eq_radius, "equivalent radius");

  // The TCP speed is measured relative to the working frame, which the joint group may move as well (e.g. a part on a
  // positioner). The poses below are all TCP relative to the working frame.
  // Chain joints outside the joint group, including mimic joints, hold their current environment values, as they do in
  // the joint group.
  RelativeTCPKinematics kin =
      RelativeTCPKinematics::build(env, jg->getJointIds(), manip_info.working_frame, manip_info.tcp_frame, tcp_offset);

  try
  {
    InstructionsTrajectory trajectory(composite_instruction);

    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
    KDL::Path_Composite path;
    std::vector<double> lengths;
    double inverse_max_path_acc = 0.0;
    for (Eigen::Index i = 1; i < trajectory.size(); ++i)
    {
      // Perform FK to get Cartesian poses
      KDL::Frame start;
      tesseract::kinematics::EigenToKDL(kin.calcPose(trajectory.getPosition(i - 1)), start);

      KDL::Frame end;
      tesseract::kinematics::EigenToKDL(kin.calcPose(trajectory.getPosition(i)), end);

      // Convert to KDL::Path
      // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
      KDL::RotationalInterpolation* rot_interp = new KDL::RotationalInterpolation_SingleAxis();
      // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
      KDL::Path* segment = new KDL::Path_Line(start, end, rot_interp, eq_radius);

      // Add the segment to the full path
      lengths.push_back(segment->PathLength());
      path.Add(segment);

      // On a line with single-axis rotation the twist per unit path length is constant. Multiplying it by
      // s_ddot gives the two accelerations. Take the tightest bound over the whole path, in reciprocal form
      // so a component that does not move contributes zero. Repeated waypoints impose no bound.
      if (lengths.back() > 0.0)
      {
        const KDL::Twist tangent = segment->Vel(0.0, 1.0);
        const auto magnitude = [](const KDL::Vector& v) { return std::hypot(v.x(), v.y(), v.z()); };
        inverse_max_path_acc = std::max({ inverse_max_path_acc,
                                          magnitude(tangent.vel) / max_translational_acc,
                                          magnitude(tangent.rot) / max_rotational_acc });
      }
    }

    // The joint path as a function of the TCP path length s, which the profile below turns into a function of time
    const std::vector<Eigen::VectorXd> dq_ds = computeJointPathDerivatives(trajectory, lengths);

    const double s_total = path.PathLength();

    // A stationary trajectory (a single waypoint, or all waypoints at the same joint positions) is valid: there is
    // nothing to time, so parameterize it with zero dynamics like the other time parameterizations do.
    if (s_total < std::numeric_limits<double>::epsilon())
    {
      TESSERACT_LOG_DEBUG("ConstantTCPSpeedParameterization: path has zero length, parameterizing with 0.0 dynamics.");
      const Eigen::VectorXd zeros = Eigen::VectorXd::Zero(trajectory.dof());
      for (Eigen::Index i = 0; i < trajectory.size(); ++i)
        trajectory.setData(i, zeros, zeros, 0.0);

      return true;
    }

    // Create a single trapezoidal profile over the full path
    checkPositiveFinite(inverse_max_path_acc, "inverse path acceleration limit");
    const double max_path_acc = 1.0 / inverse_max_path_acc;
    KDL::VelocityProfile_Trap profile(max_translational_vel, max_path_acc);
    profile.SetProfile(0.0, s_total);
    checkPositiveFinite(profile.Duration(), "profile duration");

    // Get end-distances of each segment
    const auto nseg = static_cast<std::size_t>(path.GetNrOfSegments());
    std::vector<double> s_end(nseg);
    for (std::size_t i = 0; i < nseg; ++i)
      s_end[i] = path.GetLengthToEndOfSegment(static_cast<int>(i));

    // The closed-form timing must agree with KDL's own profile, otherwise the timestamps describe a different profile
    // than profile.Vel(t) / profile.Acc(t). Note: s_end and s_total already include eqradius scaling for rotations, so
    // timeAtDistance() inherently accounts for eqradius.
    assert(std::abs(timeAtDistance(s_total, s_total, max_translational_vel, max_path_acc) - profile.Duration()) <
           PROFILE_TIME_TOL);

    // Update the trajectory
    assert(s_end.size() == trajectory.size() - 1);
    for (Eigen::Index i = 0; i < trajectory.size(); ++i)
    {
      // Compute the joint velocity and acceleration
      const bool is_first = (i == 0);
      const bool is_last = (i == trajectory.size() - 1);

      // The last waypoint is pinned to the profile duration to avoid any rounding gap with KDL's internal duration
      const double t =
          is_first ?
              0.0 :
              (is_last ? profile.Duration() :
                         timeAtDistance(
                             s_end[static_cast<std::size_t>(i - 1)], s_total, max_translational_vel, max_path_acc));

      // Both follow the joint path, q_dot = dq/ds * s_dot and q_dot_dot = dq/ds * s_dot_dot, because dq/ds is constant
      // along a segment. Solving J * q_dot = x_dot instead leaves the joint path: for a redundant group it returns the
      // minimum-norm solution, which moves joints the path holds still. A waypoint takes the segment that ends at it.
      const Eigen::VectorXd& derivative = dq_ds[is_first ? 0 : static_cast<std::size_t>(i - 1)];
      Eigen::VectorXd joint_vel = derivative * profile.Vel(t);

      // The trajectory is rest-to-rest by construction. Guard against numerical residue at the end points.
      if (is_first || is_last)
        joint_vel.setZero();

      const Eigen::VectorXd joint_acc = derivative * profile.Acc(t);

      // Update the trajectory container
      trajectory.setData(i, joint_vel, joint_acc, t);
    }
  }
  catch (KDL::Error& e)
  {
    if (tesseract::common::isLogLevelEnabled(spdlog::level::err))
    {
      std::stringstream ss;
      ss << "KDL Error #" << e.GetType() << ": " << e.Description();
      TESSERACT_LOG_ERROR("{}", ss.str().c_str());
    }
    return false;
  }
  catch (const std::exception& ex)
  {
    TESSERACT_LOG_ERROR("{}", ex.what());
    return false;
  }

  return true;
}

}  // namespace tesseract::time_parameterization
