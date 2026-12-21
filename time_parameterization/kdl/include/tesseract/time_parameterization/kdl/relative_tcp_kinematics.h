/**
 * @file relative_tcp_kinematics.h
 * @brief Kinematics of a tool center point (TCP) relative to a working frame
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

#ifndef TESSERACT_TIME_PARAMETERIZATION_RELATIVE_TCP_KINEMATICS_H
#define TESSERACT_TIME_PARAMETERIZATION_RELATIVE_TCP_KINEMATICS_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/fwd.h>
#include <tesseract/common/types.h>
#include <tesseract/environment/fwd.h>

namespace tesseract::time_parameterization
{
/** @brief Base class of the errors raised by RelativeTCPKinematics */
class RelativeTCPKinematicsError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/** @brief A joint of the group is not in the scene graph */
class UnknownGroupJointError : public RelativeTCPKinematicsError
{
public:
  using RelativeTCPKinematicsError::RelativeTCPKinematicsError;
};

/** @brief The scene graph has no kinematic chain between the working frame and the TCP frame */
class TCPChainParseError : public RelativeTCPKinematicsError
{
public:
  using RelativeTCPKinematicsError::RelativeTCPKinematicsError;
};

/** @brief A joint is listed more than once in the joints of the group */
class DuplicateGroupJointError : public RelativeTCPKinematicsError
{
public:
  using RelativeTCPKinematicsError::RelativeTCPKinematicsError;
};

/** @brief A joint vector does not have one entry per joint of the group */
class JointVectorSizeError : public RelativeTCPKinematicsError
{
public:
  using RelativeTCPKinematicsError::RelativeTCPKinematicsError;
};

/** @brief A KDL solver reported an error */
class KDLSolverError : public RelativeTCPKinematicsError
{
public:
  using RelativeTCPKinematicsError::RelativeTCPKinematicsError;
};

/**
 * @brief Pose, Jacobian and Jacobian derivative of a TCP relative to a working frame
 * @details The kinematic chain runs from the working frame to the TCP frame through the scene graph, going up to the
 * common ancestor (with reversed joints) and down to the TCP frame, followed by the fixed TCP offset. Both ends may be
 * moved by the group, e.g. a robot holding the tool while a positioner moves the part that carries the working frame.
 *
 * A chain joint moves if and only if it is a joint of the group. Chain joints outside the group, including mimic
 * joints, are held at their state value, matching JointGroup forward kinematics: their segment is the fixed transform
 * between its links in the scene state. That covers a positioner or turntable outside the group parked where the state
 * puts it, and floating, planar or any other joints the group does not drive. Held joints have zero velocity, so they
 * add nothing to the Jacobian.
 *
 * Tesseract does not propagate mimic relations (the state solver and JointGroup ignore them), so a chain mimic joint
 * whose leader is in the group is held at its state value, not moved with its leader. This keeps the timed TCP path
 * equal to the path the planners and collision checks use.
 *
 * All joint vectors are in the group's joint order. Joints of the group that are not on the chain do not move the TCP
 * relative to the working frame, so their Jacobian columns are zero.
 *
 * Twists, Jacobians and their derivatives are expressed in the working frame with the TCP as reference point, i.e. the
 * linear part is the velocity of the TCP point relative to the working frame.
 *
 * The KDL solvers keep scratch state, so the calc functions are not const and an instance must not be shared between
 * threads.
 */
class RelativeTCPKinematics
{
public:
  using Vector6d = Eigen::Matrix<double, 6, 1>;

  /**
   * @brief Build the chain from the working frame to the TCP and map its joints onto the joints of a group
   * @details The scene graph and the scene state both come from the environment, so the joints held at their state
   * values are those of the scene graph the chain is parsed from. A joint group the environment creates for the same
   * joints (Environment::getJointGroup) is built from the same scene graph and current state, so its forward kinematics
   * agrees with this chain.
   *
   * The scene graph and the state are read in two separate calls to the environment, so a concurrent writer to the
   * environment can make them inconsistent; the caller must not modify the environment while this runs.
   * @param env The environment providing the scene graph and the current state
   * @param joint_ids The joints of the group, in the order of the joint vectors passed to the calc functions
   * @param working_frame The frame the TCP motion is measured and expressed in
   * @param tcp_frame The link the TCP is attached to
   * @param tcp_offset The TCP pose relative to the tcp_frame
   * @throws DuplicateGroupJointError If a joint is listed more than once in joint_ids
   * @throws UnknownGroupJointError If a joint of the group is not in the scene graph
   * @throws TCPChainParseError If the scene graph has no chain between working_frame and tcp_frame, or the scene state
   * has no transform for a link on the chain
   */
  static RelativeTCPKinematics build(const tesseract::environment::Environment& env,
                                     const std::vector<tesseract::common::JointId>& joint_ids,
                                     const tesseract::common::LinkId& working_frame,
                                     const tesseract::common::LinkId& tcp_frame,
                                     const Eigen::Isometry3d& tcp_offset);

  ~RelativeTCPKinematics();
  RelativeTCPKinematics(const RelativeTCPKinematics&) = delete;
  RelativeTCPKinematics& operator=(const RelativeTCPKinematics&) = delete;
  RelativeTCPKinematics(RelativeTCPKinematics&&) noexcept;
  RelativeTCPKinematics& operator=(RelativeTCPKinematics&&) noexcept;

  /** @brief Number of joints of the group, the size of every joint vector */
  Eigen::Index numJoints() const;

  /**
   * @brief Pose of the TCP in the working frame
   * @param q Joint positions in group order
   * @throws JointVectorSizeError, KDLSolverError
   */
  Eigen::Isometry3d calcPose(const Eigen::Ref<const Eigen::VectorXd>& q);

  /**
   * @brief Jacobian of the TCP relative to the working frame, 6 x numJoints()
   * @param q Joint positions in group order
   * @throws JointVectorSizeError, KDLSolverError
   */
  Eigen::MatrixXd calcJacobian(const Eigen::Ref<const Eigen::VectorXd>& q);

  /**
   * @brief The product J_dot * q_dot of the derivative of the Jacobian and the joint velocities
   * @param q Joint positions in group order
   * @param q_dot Joint velocities in group order
   * @throws JointVectorSizeError, KDLSolverError
   */
  Vector6d calcJacobianDotQDot(const Eigen::Ref<const Eigen::VectorXd>& q,
                               const Eigen::Ref<const Eigen::VectorXd>& q_dot);

private:
  struct Implementation;
  std::unique_ptr<Implementation> impl_;

  explicit RelativeTCPKinematics(std::unique_ptr<Implementation> impl);
};

}  // namespace tesseract::time_parameterization

#endif  // TESSERACT_TIME_PARAMETERIZATION_RELATIVE_TCP_KINEMATICS_H
