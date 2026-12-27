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
#include <tesseract/environment/environment.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>

// KDL SDK
#include <kdl/velocityprofile_trap.hpp>
#include <kdl/utilities/error.h>

// Eigen SDK
#include <Eigen/Geometry>

// Standard
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <optional>
#include <utility>
#include <vector>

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
constexpr double PROFILE_TIME_TOL = 1e-6;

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

/**
 * @brief Verify the common joint order before computing FK or writing dynamics.
 * @details A permutation of the group's joints is valid. The order must stay fixed because the joint path
 * derivatives subtract consecutive position vectors and the outputs use those same columns.
 */
std::optional<std::vector<tesseract::common::JointId>>
waypointJointOrder(const std::vector<std::reference_wrapper<tesseract::command_language::InstructionPoly>>& moves,
                   const std::vector<tesseract::common::JointId>& group_ids)
{
  using namespace tesseract::command_language;
  std::vector<tesseract::common::JointId> order;
  for (std::size_t i = 0; i < moves.size(); ++i)
  {
    const auto& waypoint = moves[i].get().as<MoveInstructionPoly>().getWaypoint();
    if (!waypoint.isStateWaypoint())
    {
      TESSERACT_LOG_ERROR("ConstantTCPSpeedParameterization: waypoint {} must be a state waypoint", i);
      return std::nullopt;
    }

    const auto& state = waypoint.as<StateWaypointPoly>();
    if (i == 0)
    {
      order = state.getJointIds();
      if (!std::is_permutation(order.begin(), order.end(), group_ids.begin(), group_ids.end()))
      {
        TESSERACT_LOG_ERROR("ConstantTCPSpeedParameterization: waypoint 0 must list each group joint exactly once");
        return std::nullopt;
      }
    }
    else if (state.getJointIds() != order)
    {
      TESSERACT_LOG_ERROR("ConstantTCPSpeedParameterization: waypoint {} must match waypoint 0's joint order", i);
      return std::nullopt;
    }

    const auto& position = state.getPosition();
    if (position.size() != static_cast<Eigen::Index>(order.size()) || !position.allFinite())
    {
      TESSERACT_LOG_ERROR("ConstantTCPSpeedParameterization: waypoint {} needs one finite position per joint", i);
      return std::nullopt;
    }
  }
  return order;
}

/** @brief A coupled turn is too large to infer its rotation from endpoint poses. */
class AmbiguousTCPRotationError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/** @brief Indices of revolute joints on the working-frame to TCP chain, in waypoint order.
 * @details In the relative Jacobian an angular column is a unit axis or exactly zero for a slide or an
 * off-chain joint. Its direction can change with configuration but membership is constant.
 */
std::vector<Eigen::Index> rotaryColumns(const Eigen::MatrixXd& jacobian)
{
  std::vector<Eigen::Index> columns;
  for (Eigen::Index j = 0; j < jacobian.cols(); ++j)
    if (!jacobian.col(j).tail<3>().isZero(0.0))
      columns.push_back(j);
  return columns;
}

/** @brief Relative angular travel in radians, preserving the winding of a single moving rotary joint.
 * @details The sum of absolute joint turns bounds angular travel along a straight joint segment. With
 * multiple moving axes it cannot exclude a turn beyond pi unless that sum is at most pi. In that case
 * the ordinary shortest rotation models the segment. Otherwise require intermediate joint waypoints.
 */
double segmentRotation(const InstructionsTrajectory& trajectory,
                       Eigen::Index end_index,
                       const std::vector<Eigen::Index>& rotary_columns,
                       const Eigen::Isometry3d& start,
                       const Eigen::Isometry3d& end)
{
  const auto& q0 = trajectory.getPosition(end_index - 1);
  const auto& q1 = trajectory.getPosition(end_index);
  double travel_bound = 0.0;
  std::size_t moving_axes = 0;
  for (const Eigen::Index j : rotary_columns)
  {
    if (q1[j] != q0[j])
    {
      travel_bound += std::abs(q1[j] - q0[j]);
      ++moving_axes;
    }
  }
  if (!std::isfinite(travel_bound))
    throw AmbiguousTCPRotationError("ConstantTCPSpeedParameterization: nonfinite joint travel at waypoint " +
                                    std::to_string(end_index));
  if (moving_axes <= 1)
    return travel_bound;
  if (travel_bound > M_PI)
    throw AmbiguousTCPRotationError("ConstantTCPSpeedParameterization: combined rotary travel exceeds pi radians "
                                    "between waypoints " +
                                    std::to_string(end_index - 1) + " and " + std::to_string(end_index) +
                                    ". Add intermediate joint waypoints");
  return Eigen::AngleAxisd(start.linear().transpose() * end.linear()).angle();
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

  // Measure each segment as max(distance, radius * angle). At path speed v its duration is then
  // max(distance / v, angle / omega), so both speed limits hold and the slower component sets the pace.
  const double eq_radius = max_translational_vel / max_rotational_vel;
  checkPositiveFinite(eq_radius, "equivalent radius");

  const auto joint_ids = waypointJointOrder(flattened, jg->getJointIds());
  if (!joint_ids)
    return false;

  // The TCP speed is measured relative to the working frame, which the joint group may move as well (e.g. a part on a
  // positioner). The poses below are all TCP relative to the working frame.
  // Chain joints outside the joint group, including mimic joints, hold their current environment values, as they do in
  // the joint group.
  RelativeTCPKinematics kin =
      RelativeTCPKinematics::build(env, *joint_ids, manip_info.working_frame, manip_info.tcp_frame, tcp_offset);

  try
  {
    InstructionsTrajectory trajectory(std::move(flattened));

    const auto rotary_columns = rotaryColumns(kin.calcJacobian(trajectory.getPosition(0)));
    Eigen::Isometry3d start = kin.calcPose(trajectory.getPosition(0));
    std::vector<double> lengths;
    lengths.reserve(static_cast<std::size_t>(trajectory.size() - 1));
    double inverse_max_path_acc = 0.0;
    for (Eigen::Index i = 1; i < trajectory.size(); ++i)
    {
      // KDL::Path_Line can round small components to zero and loses whole turns at the endpoints.
      const Eigen::Isometry3d end = kin.calcPose(trajectory.getPosition(i));
      const double distance = (end.translation() - start.translation()).norm();
      const double angle = segmentRotation(trajectory, i, rotary_columns, start, end);
      start = end;
      const double length = std::max(distance, eq_radius * angle);
      lengths.push_back(length);

      // The linear and angular displacements per unit path length are constant on a segment. Multiplying
      // each by s_ddot gives its acceleration. Take the tightest bound over the path in reciprocal form so
      // a stationary component contributes zero. Repeated waypoints impose no bound.
      if (length > 0.0)
      {
        inverse_max_path_acc = std::max({ inverse_max_path_acc,
                                          (distance / length) / max_translational_acc,
                                          (angle / length) / max_rotational_acc });
      }
    }

    // The joint path as a function of the TCP path length s, which the profile below turns into a function of time
    const std::vector<Eigen::VectorXd> dq_ds = computeJointPathDerivatives(trajectory, lengths);

    std::vector<double> s_end(lengths.size());
    std::partial_sum(lengths.begin(), lengths.end(), s_end.begin());
    const double s_total = s_end.empty() ? 0.0 : s_end.back();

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
    checkPositiveFinite(s_total, "total path length");
    checkPositiveFinite(inverse_max_path_acc, "inverse path acceleration limit");
    const double max_path_acc = 1.0 / inverse_max_path_acc;
    checkPositiveFinite(max_path_acc, "path acceleration limit");
    KDL::VelocityProfile_Trap profile(max_translational_vel, max_path_acc);
    profile.SetProfile(0.0, s_total);
    checkPositiveFinite(profile.Duration(), "profile duration");

    // The closed-form timing must agree with KDL's own profile, otherwise the timestamps describe a different profile
    // than profile.Vel(t) / profile.Acc(t). Note: s_end and s_total already include eqradius scaling for rotations, so
    // timeAtDistance() inherently accounts for eqradius.
    const double duration = timeAtDistance(s_total, s_total, max_translational_vel, max_path_acc);
    if (!std::isfinite(duration) || std::abs(duration - profile.Duration()) >= PROFILE_TIME_TOL)
    {
      TESSERACT_LOG_ERROR("ConstantTCPSpeedParameterization: the calculated duration disagrees with the KDL profile");
      return false;
    }

    // Validate the entire profile before the first write. Store only scalar path samples, independent of joint count.
    struct PathSample
    {
      double time;
      double speed;
      double acceleration;
    };
    std::vector<PathSample> samples;
    samples.reserve(static_cast<std::size_t>(trajectory.size()));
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

      // A repeated waypoint may share a timestamp. A positive segment must advance even on a very long path.
      const auto segment = is_first ? 0 : static_cast<std::size_t>(i - 1);
      if (!std::isfinite(t) ||
          (!is_first && (t < samples.back().time || (lengths[segment] > 0.0 && t <= samples.back().time))))
      {
        TESSERACT_LOG_ERROR("ConstantTCPSpeedParameterization: unrepresentable segment time at waypoint {}", i);
        return false;
      }

      // Both follow the joint path, q_dot = dq/ds * s_dot and q_dot_dot = dq/ds * s_dot_dot, because dq/ds is constant
      // along a segment. Solving J * q_dot = x_dot instead leaves the joint path: for a redundant group it returns the
      // minimum-norm solution, which moves joints the path holds still. A waypoint takes the segment that ends at it.
      const Eigen::VectorXd& derivative = dq_ds[segment];
      const double speed = (is_first || is_last) ? 0.0 : profile.Vel(t);
      const double acceleration = profile.Acc(t);
      if (!(derivative * speed).allFinite() || !(derivative * acceleration).allFinite())
      {
        TESSERACT_LOG_ERROR("ConstantTCPSpeedParameterization: nonfinite joint dynamics at waypoint {}", i);
        return false;
      }
      samples.push_back({ t, speed, acceleration });
    }

    for (std::size_t i = 0; i < samples.size(); ++i)
    {
      const auto& sample = samples[i];
      const auto& derivative = dq_ds[i == 0 ? 0 : i - 1];
      trajectory.setData(
          static_cast<Eigen::Index>(i), derivative * sample.speed, derivative * sample.acceleration, sample.time);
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
