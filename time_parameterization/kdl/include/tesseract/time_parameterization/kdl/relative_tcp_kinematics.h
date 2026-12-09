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
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/fwd.h>
#include <tesseract/common/types.h>
#include <tesseract/kinematics/fwd.h>
#include <tesseract/scene_graph/fwd.h>

namespace tesseract::time_parameterization
{
/** @brief Base class of the errors raised by RelativeTCPKinematics */
class RelativeTCPKinematicsError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/** @brief The scene graph has no kinematic chain between the working frame and the TCP frame */
class TCPChainParseError : public RelativeTCPKinematicsError
{
public:
  using RelativeTCPKinematicsError::RelativeTCPKinematicsError;
};

/**
 * @brief A joint on the chain between the working frame and the TCP frame is not a joint of the joint group, so the
 * motion of the TCP relative to the working frame is not determined by the joint group's state
 */
class ChainJointNotInGroupError : public RelativeTCPKinematicsError
{
public:
  using RelativeTCPKinematicsError::RelativeTCPKinematicsError;
};

/** @brief A joint vector does not have one entry per joint of the joint group */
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
 * moved by the joint group, e.g. a robot holding the tool while a positioner moves the part that carries the working
 * frame.
 *
 * All joint vectors are in the joint group's joint order. Joints of the group that are not on the chain do not move
 * the TCP relative to the working frame, so their Jacobian columns are zero.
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
   * @brief Build the chain from the working frame to the TCP and map its joints onto the joint group
   * @param scene_graph The scene graph the joint group was created from
   * @param joint_group The joint group whose joint vectors are passed to the calc functions
   * @param working_frame The frame the TCP motion is measured and expressed in
   * @param tcp_frame The link the TCP is attached to
   * @param tcp_offset The TCP pose relative to the tcp_frame
   * @throws TCPChainParseError If the scene graph has no chain between working_frame and tcp_frame
   * @throws ChainJointNotInGroupError If a joint on the chain is not a joint of the joint group
   */
  static RelativeTCPKinematics build(const tesseract::scene_graph::SceneGraph& scene_graph,
                                     const tesseract::kinematics::JointGroup& joint_group,
                                     const tesseract::common::LinkId& working_frame,
                                     const tesseract::common::LinkId& tcp_frame,
                                     const Eigen::Isometry3d& tcp_offset);

  ~RelativeTCPKinematics();
  RelativeTCPKinematics(const RelativeTCPKinematics&) = delete;
  RelativeTCPKinematics& operator=(const RelativeTCPKinematics&) = delete;
  RelativeTCPKinematics(RelativeTCPKinematics&&) noexcept;
  RelativeTCPKinematics& operator=(RelativeTCPKinematics&&) noexcept;

  /** @brief Number of joints of the joint group, the size of every joint vector */
  Eigen::Index numJoints() const;

  /**
   * @brief Pose of the TCP in the working frame
   * @param q Joint positions in joint group order
   * @throws JointVectorSizeError, KDLSolverError
   */
  Eigen::Isometry3d calcPose(const Eigen::Ref<const Eigen::VectorXd>& q);

  /**
   * @brief Jacobian of the TCP relative to the working frame, 6 x numJoints()
   * @param q Joint positions in joint group order
   * @throws JointVectorSizeError, KDLSolverError
   */
  Eigen::MatrixXd calcJacobian(const Eigen::Ref<const Eigen::VectorXd>& q);

  /**
   * @brief The product J_dot * q_dot of the derivative of the Jacobian and the joint velocities
   * @param q Joint positions in joint group order
   * @param q_dot Joint velocities in joint group order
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
