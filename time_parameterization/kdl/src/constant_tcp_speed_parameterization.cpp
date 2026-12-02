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
#include <tesseract/time_parameterization/instructions_trajectory.h>

// Tesseract SDK
#include <tesseract/common/logging.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/utils.h>
#include <tesseract/kinematics/kdl/kdl_utils.h>
#include <tesseract/environment/environment.h>
#include <tesseract/command_language/composite_instruction.h>

// KDL SDK
#include <kdl/chainjnttojacdotsolver.hpp>
#include <kdl/path_line.hpp>
#include <kdl/path_composite.hpp>
#include <kdl/rotational_interpolation_sa.hpp>
#include <kdl/trajectory_segment.hpp>
#include <kdl/trajectory_composite.hpp>
#include <kdl/velocityprofile_trap.hpp>
#include <kdl/velocityprofile_traphalf.hpp>
#include <kdl/utilities/error.h>

// Eigen SDK
#include <Eigen/Geometry>

// Standard
#include <algorithm>
#include <limits>

Eigen::VectorXd fromKDL(const KDL::Twist& k)
{
  Eigen::VectorXd out(6);
  for (int i = 0; i < 6; ++i)
    out[i] = k[i];
  return out;
}

namespace tesseract::time_parameterization
{
Eigen::VectorXd computeJointVelocity(const Eigen::MatrixXd& jac, const KDL::Twist& x_dot, const Eigen::VectorXd& q)
{
  const Eigen::Index dof = q.size();
  Eigen::VectorXd q_dot(dof);
  // if (dof == 6)
  // {
  //   q_dot = jac.colPivHouseholderQr().solve(fromKDL(x_dot));
  // }
  // else
  // {
  if (!tesseract::kinematics::solvePInv(jac, fromKDL(x_dot), q_dot))
    throw std::runtime_error("Failed to solve pseudo-inverse for joint velocity calculation");
  // }

  return q_dot;
}

Eigen::VectorXd computeJointAcceleration(KDL::ChainJntToJacDotSolver& solver,
                                         const Eigen::MatrixXd& jac,
                                         const KDL::Twist& x_dot_dot,
                                         const Eigen::VectorXd& q,
                                         const Eigen::VectorXd& q_dot)
{
  // Compute the derivative of the Jacobian
  KDL::JntArrayVel jnt_array;
  jnt_array.q.data = q;
  jnt_array.qdot.data = q_dot;
  KDL::Twist jac_dot_q_dot;
  {
    int error = solver.JntToJacDot(jnt_array, jac_dot_q_dot);
    if (error != 0)
      throw std::runtime_error(solver.strError(error));
  }

  // Compute the joint accelerations
  // d/dt(x_dot) = d/dt(J * q_dot)
  // x_dot_dot = J_dot * q_dot + J * q_dot_dot
  // qdotdot = J^(-1) * (x_dot_dot - J_dot_q_dot)
  Eigen::VectorXd twist = fromKDL(x_dot_dot - jac_dot_q_dot);

  Eigen::Index dof = q.size();
  Eigen::VectorXd q_dot_dot(dof);
  // if (dof == 6)
  // {
  //   q_dot_dot = jac.colPivHouseholderQr().solve(twist);
  // }
  // else
  // {
  if (!tesseract::kinematics::solvePInv(jac, twist, q_dot_dot))
    throw std::runtime_error("Failed to solve pseudo-inverse for acceleration calculation");
  // }

  return q_dot_dot;
}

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

  if (ci_profile->max_translational_velocity < 0.0)
    throw std::runtime_error("ConstantTCPSpeedParameterization, max_translational_velocity must be greater than zero!");

  if (ci_profile->max_rotational_velocity < 0.0)
    throw std::runtime_error("ConstantTCPSpeedParameterization, max_rotational_velocity must be greater than zero!");

  if (ci_profile->max_translational_acceleration < 0.0)
    throw std::runtime_error("ConstantTCPSpeedParameterization, max_translational_acceleration must be greater than "
                             "zero!");

  if (ci_profile->max_rotational_acceleration < 0.0)
    throw std::runtime_error("ConstantTCPSpeedParameterization, max_rotational_acceleration must be greater than "
                             "zero!");

  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (!((ci_profile->max_velocity_scaling_factor > 0.0) && (ci_profile->max_velocity_scaling_factor <= 1.0)))
    throw std::runtime_error("ConstantTCPSpeedParameterization, velocity scale factor must be greater than zero!");

  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (!((ci_profile->max_acceleration_scaling_factor > 0.0) && (ci_profile->max_acceleration_scaling_factor <= 1.0)))
    throw std::runtime_error("ConstantTCPSpeedParameterization, acceleration scale factor must be greater than zero!");

  // Compute
  const double max_translational_vel = ci_profile->max_velocity_scaling_factor * ci_profile->max_translational_velocity;
  const double max_translational_acc =
      ci_profile->max_acceleration_scaling_factor * ci_profile->max_translational_acceleration;
  const double max_rotational_vel = ci_profile->max_velocity_scaling_factor * ci_profile->max_rotational_velocity;
  const double max_rotational_acc =
      ci_profile->max_acceleration_scaling_factor * ci_profile->max_rotational_acceleration;
  const double eqr_vel = max_translational_vel / max_rotational_vel;  // from velocity ratio
  const double eqr_acc = max_translational_acc / max_rotational_acc;  // from acceleration ratio
  const double eq_radius = std::min(eqr_vel, eqr_acc);

  // Construct the KDL chain
  tesseract::kinematics::KDLChainData data;
  if (!tesseract::kinematics::parseSceneGraph(data, *env.getSceneGraph(), jg->getBaseLinkId(), manip_info.tcp_frame))
    throw std::runtime_error("Failed to construct KDL chain");

  // Create a Jacobian derivative solver
  KDL::ChainJntToJacDotSolver solver(data.robot_chain);

  try
  {
    InstructionsTrajectory trajectory(composite_instruction);

    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
    KDL::Path_Composite path;
    /** @brief Making this thread_local does not help because it is not called enough during planning */
    tesseract::common::LinkIdTransformMap transforms;
    Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };
    for (Eigen::Index i = 1; i < trajectory.size(); ++i)
    {
      const Eigen::VectorXd& start_joints = trajectory.getPosition(i - 1);
      const Eigen::VectorXd& end_joints = trajectory.getPosition(i);

      // Perform FK to get Cartesian poses
      KDL::Frame start;
      jg->calcFwdKin(transforms, start_joints);
      pose = transforms.at(manip_info.tcp_frame) * tcp_offset;
      tesseract::kinematics::EigenToKDL(pose, start);

      KDL::Frame end;
      jg->calcFwdKin(transforms, end_joints);
      pose = transforms.at(manip_info.tcp_frame) * tcp_offset;
      tesseract::kinematics::EigenToKDL(pose, end);

      // Convert to KDL::Path
      // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
      KDL::RotationalInterpolation* rot_interp = new KDL::RotationalInterpolation_SingleAxis();
      // NOLINTNEXTLINE(cppcoreguidelines-owning-memory)
      KDL::Path* segment = new KDL::Path_Line(start, end, rot_interp, eq_radius);

      // Add the segment to the full path
      path.Add(segment);
    }

    // Total "distance" in s-domain (linear + eqradius*rotational)
    double s_total = path.PathLength();

    // A stationary trajectory (a single waypoint, or all waypoints at the same TCP pose) is valid: there is nothing to
    // time, so parameterize it with zero dynamics like the other time parameterizations do.
    if (s_total < std::numeric_limits<double>::epsilon())
    {
      TESSERACT_LOG_DEBUG("ConstantTCPSpeedParameterization: path has zero length, parameterizing with 0.0 dynamics.");
      const Eigen::VectorXd zeros = Eigen::VectorXd::Zero(trajectory.dof());
      for (Eigen::Index i = 0; i < trajectory.size(); ++i)
        trajectory.setData(i, zeros, zeros, 0.0);

      return true;
    }

    // Create a single trapezoidal profile over the full path
    KDL::VelocityProfile_Trap profile(max_translational_vel, max_translational_acc);
    profile.SetProfile(0.0, s_total);

    // Use one Trajectory_Segment for the composite path + profile
    KDL::Trajectory_Segment traj(&path, &profile, /*aggregate=*/false);

    // Get end-distances of each segment
    const auto nseg = static_cast<std::size_t>(path.GetNrOfSegments());
    std::vector<double> s_end(nseg);
    for (std::size_t i = 0; i < nseg; ++i)
      s_end[i] = path.GetLengthToEndOfSegment(static_cast<int>(i));

    // The closed-form timing must agree with KDL's own profile, otherwise the timestamps describe a different profile
    // than traj.Vel(t) / traj.Acc(t). Note: s_end and s_total already include eqradius scaling for rotations, so
    // timeAtDistance() inherently accounts for eqradius.
    assert(std::abs(timeAtDistance(s_total, s_total, max_translational_vel, max_translational_acc) -
                    profile.Duration()) < 1e-6);

    // Update the trajectory
    assert(s_end.size() == trajectory.size() - 1);
    for (Eigen::Index i = 0; i < trajectory.size(); ++i)
    {
      // Compute the joint velocity and acceleration
      const bool is_first = (i == 0);
      const bool is_last = (i == trajectory.size() - 1);
      const Eigen::VectorXd& joints = trajectory.getPosition(i);

      // The last waypoint is pinned to the profile duration to avoid any rounding gap with KDL's internal duration
      const double t =
          is_first ?
              0.0 :
              (is_last ?
                   profile.Duration() :
                   timeAtDistance(
                       s_end[static_cast<std::size_t>(i - 1)], s_total, max_translational_vel, max_translational_acc));
      const KDL::Twist vel = traj.Vel(t);
      const KDL::Twist acc = traj.Acc(t);
      const Eigen::MatrixXd jac = jg->calcJacobian(joints, manip_info.tcp_frame, tcp_offset.translation());
      Eigen::VectorXd joint_vel = computeJointVelocity(jac, vel, joints);

      // The trajectory is rest-to-rest by construction. Guard against numerical residue at the end points.
      if (is_first || is_last)
        joint_vel.setZero();

      const Eigen::VectorXd joint_acc = computeJointAcceleration(solver, jac, acc, joints, joint_vel);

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
