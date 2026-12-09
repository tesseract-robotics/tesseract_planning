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
#include <tesseract/environment/environment.h>
#include <tesseract/kinematics/kdl/kdl_utils.h>
#include <tesseract/scene_graph/graph.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/scene_graph/scene_state.h>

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
#include <optional>
#include <utility>
#include <vector>

namespace tesseract::time_parameterization
{
struct RelativeTCPKinematics::Implementation
{
  Implementation(const KDL::Chain& chain_in, std::vector<Eigen::Index> chain_to_group_in, Eigen::Index num_joints_in)
    : chain(chain_in)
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

  /** @brief Index into the group's joint vector of each moving chain joint, in chain order */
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
                                 " entries, the group has " + std::to_string(num_joints) + " joints");
  }

  /** @brief Copy the moving chain joints out of a group joint vector, in chain order */
  void gather(const Eigen::Ref<const Eigen::VectorXd>& group_vec, Eigen::VectorXd& chain_vec) const
  {
    for (std::size_t j = 0; j < chain_to_group.size(); ++j)
      chain_vec[static_cast<Eigen::Index>(j)] = group_vec[chain_to_group[j]];
  }
};

namespace
{
/** @brief Index of a joint in the group's joint order, if it is a joint of the group */
std::optional<Eigen::Index> groupIndex(const std::vector<tesseract::common::JointId>& group_joint_ids,
                                       const tesseract::common::JointId& joint_id)
{
  const auto it = std::find(group_joint_ids.begin(), group_joint_ids.end(), joint_id);
  if (it == group_joint_ids.end())
    return std::nullopt;
  return static_cast<Eigen::Index>(std::distance(group_joint_ids.begin(), it));
}

/**
 * @brief Transform from one link to another in the scene state
 * @throws TCPChainParseError If the scene state has no transform for either link
 */
KDL::Frame stateTransform(const tesseract::scene_graph::SceneState& scene_state,
                          const tesseract::common::LinkId& from,
                          const tesseract::common::LinkId& to)
{
  const auto from_it = scene_state.link_transforms.find(from);
  const auto to_it = scene_state.link_transforms.find(to);
  if (from_it == scene_state.link_transforms.end() || to_it == scene_state.link_transforms.end())
    throw TCPChainParseError("RelativeTCPKinematics: the scene state has no transform between links '" + from.name() +
                             "' and '" + to.name() + "' of the chain");

  KDL::Frame frame;
  tesseract::kinematics::EigenToKDL(from_it->second.inverse() * to_it->second, frame);
  return frame;
}
}  // namespace

RelativeTCPKinematics RelativeTCPKinematics::build(const tesseract::environment::Environment& env,
                                                   const std::vector<tesseract::common::JointId>& joint_ids,
                                                   const tesseract::common::LinkId& working_frame,
                                                   const tesseract::common::LinkId& tcp_frame,
                                                   const Eigen::Isometry3d& tcp_offset)
{
  const std::shared_ptr<const tesseract::scene_graph::SceneGraph> scene_graph_ptr = env.getSceneGraph();
  const tesseract::scene_graph::SceneGraph& scene_graph = *scene_graph_ptr;
  const tesseract::scene_graph::SceneState scene_state = env.getState();
  for (auto it = joint_ids.begin(); it != joint_ids.end(); ++it)
  {
    const tesseract::common::JointId& joint_id = *it;
    if (std::find(std::next(it), joint_ids.end(), joint_id) != joint_ids.end())
      throw DuplicateGroupJointError("RelativeTCPKinematics: joint '" + joint_id.name() +
                                     "' is listed more than once in the joints of the group");
    if (scene_graph.getJoint(joint_id) == nullptr)
      throw UnknownGroupJointError("RelativeTCPKinematics: joint '" + joint_id.name() +
                                   "' of the group is not in the scene graph");
  }

  // KDL::Tree::getChain walks up from the working frame to the common ancestor with reversed joints and then down to
  // the TCP frame, so the chain describes the TCP relative to the working frame even if both move
  tesseract::kinematics::KDLChainData data;
  if (!tesseract::kinematics::parseSceneGraph(data, scene_graph, working_frame, tcp_frame))
    throw TCPChainParseError("RelativeTCPKinematics: no kinematic chain from working frame '" + working_frame.name() +
                             "' to TCP frame '" + tcp_frame.name() + "'");

  // Every segment, reversed or not, keeps the name of its joint and is named after the link at its tip, so it runs
  // from the previous segment's link (the working frame for the first) to its own. A joint moves if and only if it is
  // a joint of the group. Every other segment (fixed, floating, mimic or any joint outside the group) is held where the
  // scene state puts it, as the joint group's forward kinematics does: it becomes the fixed state transform between its
  // links. Tesseract does not propagate mimic relations, so a mimic joint is held even if its leader is in the group.
  KDL::Chain chain;
  std::vector<Eigen::Index> chain_to_group;
  tesseract::common::LinkId segment_base = working_frame;
  for (unsigned int i = 0; i < data.robot_chain.getNrOfSegments(); ++i)
  {
    const KDL::Segment& segment = data.robot_chain.getSegment(i);
    const tesseract::common::LinkId segment_tip(segment.getName());
    const tesseract::common::JointId joint_id(segment.getJoint().getName());
    if (scene_graph.getJoint(joint_id) == nullptr)
      throw TCPChainParseError("RelativeTCPKinematics: chain joint '" + joint_id.name() +
                               "' is not in the scene graph");

    const std::optional<Eigen::Index> group_index =
        segment.getJoint().getType() != KDL::Joint::None ? groupIndex(joint_ids, joint_id) : std::nullopt;
    if (group_index)
    {
      chain.addSegment(segment);
      chain_to_group.push_back(*group_index);
    }
    else
    {
      chain.addSegment(KDL::Segment(segment.getName(),
                                    KDL::Joint(joint_id.name(), KDL::Joint::None),
                                    stateTransform(scene_state, segment_base, segment_tip)));
    }
    segment_base = segment_tip;
  }
  if (segment_base != tcp_frame)
    throw TCPChainParseError("RelativeTCPKinematics: the chain from working frame '" + working_frame.name() +
                             "' ends at link '" + segment_base.name() + "' instead of TCP frame '" + tcp_frame.name() +
                             "'");

  // Carry the chain on to the TCP so the Jacobian and its derivative both refer to the TCP point
  KDL::Frame kdl_tcp_offset;
  tesseract::kinematics::EigenToKDL(tcp_offset, kdl_tcp_offset);
  chain.addSegment(KDL::Segment(KDL::Joint(KDL::Joint::None), kdl_tcp_offset));

  return RelativeTCPKinematics(
      std::make_unique<Implementation>(chain, std::move(chain_to_group), static_cast<Eigen::Index>(joint_ids.size())));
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
