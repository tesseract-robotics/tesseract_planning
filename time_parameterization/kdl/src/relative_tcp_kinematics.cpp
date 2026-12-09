/**
 * @file relative_tcp_kinematics.cpp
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
#include <tesseract/time_parameterization/kdl/relative_tcp_kinematics.h>

// Tesseract SDK
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/kdl/kdl_utils.h>

// KDL SDK
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chainjnttojacdotsolver.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/jntarrayvel.hpp>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

// Standard
#include <algorithm>
#include <iterator>
#include <utility>
#include <vector>

namespace tesseract::time_parameterization
{
struct RelativeTCPKinematics::Implementation
{
  Implementation(KDL::Chain chain_in, std::vector<Eigen::Index> chain_to_group_in, Eigen::Index num_joints_in)
    : chain(std::move(chain_in))
    , chain_to_group(std::move(chain_to_group_in))
    , num_joints(num_joints_in)
    , fk_solver(chain)
    , jac_solver(chain)
    , jac_dot_solver(chain)
    , q_chain(chain.getNrOfJoints())
    , q_vel_chain(chain.getNrOfJoints())
    , jac_chain(chain.getNrOfJoints())
  {
  }

  // The KDL solvers keep a reference to the chain, so the chain must be declared first and never move
  KDL::Chain chain;

  /** @brief Index into the joint group's joint vector of each chain joint, in chain order */
  std::vector<Eigen::Index> chain_to_group;
  Eigen::Index num_joints;

  KDL::ChainFkSolverPos_recursive fk_solver;
  KDL::ChainJntToJacSolver jac_solver;
  KDL::ChainJntToJacDotSolver jac_dot_solver;

  KDL::JntArray q_chain;
  KDL::JntArrayVel q_vel_chain;
  KDL::Jacobian jac_chain;

  void checkSize(const Eigen::Ref<const Eigen::VectorXd>& vec, const char* what) const
  {
    if (vec.size() != num_joints)
      throw JointVectorSizeError("RelativeTCPKinematics: " + std::string(what) + " has " + std::to_string(vec.size()) +
                                 " entries, the joint group has " + std::to_string(num_joints) + " joints");
  }

  /** @brief Copy the chain joints out of a joint group vector, in chain order */
  void gather(const Eigen::Ref<const Eigen::VectorXd>& group_vec, Eigen::VectorXd& chain_vec) const
  {
    for (std::size_t j = 0; j < chain_to_group.size(); ++j)
      chain_vec[static_cast<Eigen::Index>(j)] = group_vec[chain_to_group[j]];
  }
};

RelativeTCPKinematics RelativeTCPKinematics::build(const tesseract::scene_graph::SceneGraph& scene_graph,
                                                   const tesseract::kinematics::JointGroup& joint_group,
                                                   const tesseract::common::LinkId& working_frame,
                                                   const tesseract::common::LinkId& tcp_frame,
                                                   const Eigen::Isometry3d& tcp_offset)
{
  // KDL::Tree::getChain walks up from the working frame to the common ancestor with reversed joints and then down to
  // the TCP frame, so the chain describes the TCP relative to the working frame even if both move
  tesseract::kinematics::KDLChainData data;
  if (!tesseract::kinematics::parseSceneGraph(data, scene_graph, working_frame, tcp_frame))
    throw TCPChainParseError("RelativeTCPKinematics: no kinematic chain from working frame '" + working_frame.name() +
                             "' to TCP frame '" + tcp_frame.name() + "'");

  // Carry the chain on to the TCP so the Jacobian and its derivative both refer to the TCP point
  KDL::Frame kdl_tcp_offset;
  tesseract::kinematics::EigenToKDL(tcp_offset, kdl_tcp_offset);
  data.robot_chain.addSegment(KDL::Segment(KDL::Joint(KDL::Joint::None), kdl_tcp_offset));

  // Reversed segments keep the name of their joint, so chain joints are matched to the group by joint id
  const std::vector<tesseract::common::JointId>& group_joint_ids = joint_group.getJointIds();
  std::vector<Eigen::Index> chain_to_group;
  chain_to_group.reserve(data.joint_ids.size());
  for (const auto& joint_id : data.joint_ids)
  {
    const auto it = std::find(group_joint_ids.begin(), group_joint_ids.end(), joint_id);
    if (it == group_joint_ids.end())
      throw ChainJointNotInGroupError("RelativeTCPKinematics: joint '" + joint_id.name() +
                                      "' on the chain from working frame '" + working_frame.name() +
                                      "' to TCP frame '" + tcp_frame.name() + "' is not in joint group '" +
                                      joint_group.getName() + "'");

    chain_to_group.push_back(static_cast<Eigen::Index>(std::distance(group_joint_ids.begin(), it)));
  }

  return RelativeTCPKinematics(std::make_unique<Implementation>(
      std::move(data.robot_chain), std::move(chain_to_group), joint_group.numJoints()));
}

RelativeTCPKinematics::RelativeTCPKinematics(std::unique_ptr<Implementation> impl) : impl_(std::move(impl)) {}
RelativeTCPKinematics::~RelativeTCPKinematics() = default;
RelativeTCPKinematics::RelativeTCPKinematics(RelativeTCPKinematics&&) noexcept = default;
RelativeTCPKinematics& RelativeTCPKinematics::operator=(RelativeTCPKinematics&&) noexcept = default;

Eigen::Index RelativeTCPKinematics::numJoints() const { return impl_->num_joints; }

Eigen::Isometry3d RelativeTCPKinematics::calcPose(const Eigen::Ref<const Eigen::VectorXd>& q)
{
  impl_->checkSize(q, "q");
  impl_->gather(q, impl_->q_chain.data);

  KDL::Frame kdl_pose;
  const int error = impl_->fk_solver.JntToCart(impl_->q_chain, kdl_pose);
  if (error != KDL::SolverI::E_NOERROR)
    throw KDLSolverError("RelativeTCPKinematics: " + std::string(impl_->fk_solver.strError(error)));

  Eigen::Isometry3d pose;
  tesseract::kinematics::KDLToEigen(kdl_pose, pose);
  return pose;
}

Eigen::MatrixXd RelativeTCPKinematics::calcJacobian(const Eigen::Ref<const Eigen::VectorXd>& q)
{
  impl_->checkSize(q, "q");
  impl_->gather(q, impl_->q_chain.data);

  const int error = impl_->jac_solver.JntToJac(impl_->q_chain, impl_->jac_chain);
  if (error != KDL::SolverI::E_NOERROR)
    throw KDLSolverError("RelativeTCPKinematics: " + std::string(impl_->jac_solver.strError(error)));

  // Group joints that are not on the chain do not move the TCP relative to the working frame
  Eigen::MatrixXd jac = Eigen::MatrixXd::Zero(6, impl_->num_joints);
  for (std::size_t j = 0; j < impl_->chain_to_group.size(); ++j)
    jac.col(impl_->chain_to_group[j]) = impl_->jac_chain.data.col(static_cast<Eigen::Index>(j));

  return jac;
}

RelativeTCPKinematics::Vector6d
RelativeTCPKinematics::calcJacobianDotQDot(const Eigen::Ref<const Eigen::VectorXd>& q,
                                           const Eigen::Ref<const Eigen::VectorXd>& q_dot)
{
  impl_->checkSize(q, "q");
  impl_->checkSize(q_dot, "q_dot");
  impl_->gather(q, impl_->q_vel_chain.q.data);
  impl_->gather(q_dot, impl_->q_vel_chain.qdot.data);

  KDL::Twist jac_dot_q_dot;
  const int error = impl_->jac_dot_solver.JntToJacDot(impl_->q_vel_chain, jac_dot_q_dot);
  if (error != KDL::SolverI::E_NOERROR)
    throw KDLSolverError("RelativeTCPKinematics: " + std::string(impl_->jac_dot_solver.strError(error)));

  Vector6d out;
  for (int i = 0; i < 6; ++i)
    out[i] = jac_dot_q_dot[i];

  return out;
}

}  // namespace tesseract::time_parameterization
