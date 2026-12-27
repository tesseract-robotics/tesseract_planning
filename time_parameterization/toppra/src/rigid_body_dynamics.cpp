/**
 * @file rigid_body_dynamics.cpp
 * @brief The rigid-body dynamics of a joint group, built from the scene graph of the environment
 *
 * @author Jelle Feringa
 * @date December 6, 2026
 *
 * @copyright Copyright (c) 2026, Jelle Feringa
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <pinocchio/multibody.hpp>
#include <pinocchio/spatial.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/rnea-derivatives.hpp>
#include <stdexcept>
#include <string>
#include <unordered_map>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/toppra/rigid_body_dynamics.h>
#include <tesseract/scene_graph/graph.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract/scene_graph/scene_state.h>

namespace tesseract::time_parameterization
{
namespace
{
pinocchio::SE3 toSE3(const Eigen::Isometry3d& transform) { return { transform.linear(), transform.translation() }; }

/** @brief A body's spatial inertia about the origin of the frame its centre of mass is given in */
pinocchio::Inertia toInertia(double mass, const Eigen::Isometry3d& com_frame, const Eigen::Matrix3d& inertia)
{
  return toSE3(com_frame).act(pinocchio::Inertia(mass, Eigen::Vector3d::Zero(), inertia));
}

Eigen::Matrix3d inertiaMatrix(const tesseract::scene_graph::Inertial& inertial)
{
  Eigen::Matrix3d inertia;
  inertia << inertial.ixx, inertial.ixy, inertial.ixz, inertial.ixy, inertial.iyy, inertial.iyz, inertial.ixz,
      inertial.iyz, inertial.izz;
  return inertia;
}
}  // namespace

struct RigidBodyDynamics::Implementation
{
  pinocchio::Model model;
  mutable pinocchio::Data data;
  std::vector<tesseract::common::JointId> joint_ids;

  /** @brief For each joint of the group, in order, its index in the velocity vector of the model */
  std::vector<Eigen::Index> velocity_index;

  /** @brief Maps between the joint order of the group and that of the model */
  Eigen::VectorXd toModel(const Eigen::Ref<const Eigen::VectorXd>& values) const
  {
    if (values.size() != model.nv)
      throw std::length_error("RigidBodyDynamics: got " + std::to_string(values.size()) + " joint values, expected " +
                              std::to_string(model.nv));
    Eigen::VectorXd result(model.nv);
    for (std::size_t i = 0; i < velocity_index.size(); ++i)
      result[velocity_index[i]] = values[static_cast<Eigen::Index>(i)];
    return result;
  }

  Eigen::VectorXd fromModel(const Eigen::VectorXd& values) const
  {
    Eigen::VectorXd result(static_cast<Eigen::Index>(velocity_index.size()));
    for (std::size_t i = 0; i < velocity_index.size(); ++i)
      result[static_cast<Eigen::Index>(i)] = values[velocity_index[i]];
    return result;
  }
};

RigidBodyDynamics::RigidBodyDynamics(const tesseract::scene_graph::SceneGraph& scene_graph,
                                     const tesseract::scene_graph::SceneState& state,
                                     const std::vector<tesseract::common::JointId>& joint_ids,
                                     const tesseract::common::LinkId& base_link,
                                     const std::vector<Payload>& payloads)
  : impl_(std::make_unique<Implementation>())
{
  pinocchio::Model& model = impl_->model;
  impl_->joint_ids = joint_ids;

  std::unordered_map<tesseract::common::JointId, std::size_t> group_index;
  for (std::size_t i = 0; i < joint_ids.size(); ++i)
    group_index.emplace(joint_ids[i], i);

  // Gravity along -z of the world, in the frame of the base link, which is the world frame of the model
  const auto base_transform = state.link_transforms.find(base_link);
  if (base_transform == state.link_transforms.end())
    throw std::runtime_error("RigidBodyDynamics: the base link '" + base_link.name() + "' is not in the state");
  model.gravity.linear(base_transform->second.linear().transpose() * Eigen::Vector3d(0, 0, -9.81));

  // Where each link sits: the joint of the model that carries it and its placement in that joint's frame
  struct Carrier
  {
    tesseract::common::LinkId link;
    pinocchio::JointIndex joint{ 0 };
    pinocchio::SE3 placement{ pinocchio::SE3::Identity() };
  };
  std::unordered_map<tesseract::common::LinkId, Carrier> carriers;

  impl_->velocity_index.assign(joint_ids.size(), -1);
  // Pinocchio's RNEA derivatives address a subtree as a contiguous block starting at its joint.
  // Finish each child before registering its siblings, including through fixed links.
  const auto visit = [&](const auto& visit_child, const Carrier& carrier) -> void {
    carriers.emplace(carrier.link, carrier);

    // The base link is fixed to the world and carries nothing that moves
    const auto link = scene_graph.getLink(carrier.link);
    if (carrier.joint != 0 && link != nullptr && link->inertial != nullptr && link->inertial->mass > 0.0)
      model.appendBodyToJoint(carrier.joint,
                              toInertia(link->inertial->mass, link->inertial->origin, inertiaMatrix(*link->inertial)),
                              carrier.placement);

    for (const auto& joint : scene_graph.getOutboundJoints(carrier.link))
    {
      const pinocchio::SE3 origin = carrier.placement * toSE3(joint->parent_to_joint_origin_transform);
      const auto in_group = group_index.find(joint->getId());
      if (in_group == group_index.end())
      {
        // A joint outside the group keeps its value: the child follows its parent rigidly
        const auto parent = state.link_transforms.find(carrier.link);
        const auto child = state.link_transforms.find(joint->child_link_id);
        if (parent == state.link_transforms.end() || child == state.link_transforms.end())
          throw std::runtime_error("RigidBodyDynamics: the link '" + joint->child_link_id.name() +
                                   "' is not in the state");
        visit_child(visit_child,
                    Carrier{ joint->child_link_id,
                             carrier.joint,
                             carrier.placement * toSE3(parent->second.inverse() * child->second) });
        continue;
      }

      pinocchio::JointIndex index{ 0 };
      const Eigen::Vector3d axis = joint->axis.normalized();
      switch (joint->type)
      {
        case tesseract::scene_graph::JointType::REVOLUTE:
        case tesseract::scene_graph::JointType::CONTINUOUS:
          index = model.addJoint(carrier.joint, pinocchio::JointModelRevoluteUnaligned(axis), origin, joint->getName());
          break;
        case tesseract::scene_graph::JointType::PRISMATIC:
          index =
              model.addJoint(carrier.joint, pinocchio::JointModelPrismaticUnaligned(axis), origin, joint->getName());
          break;
        default:
          throw std::runtime_error("RigidBodyDynamics: the joint '" + joint->getName() +
                                   "' is neither revolute, continuous nor prismatic");
      }
      impl_->velocity_index[in_group->second] = model.joints[index].idx_v();
      visit_child(visit_child, Carrier{ joint->child_link_id, index, pinocchio::SE3::Identity() });
    }
  };
  visit(visit, Carrier{ base_link, 0, pinocchio::SE3::Identity() });

  for (std::size_t i = 0; i < joint_ids.size(); ++i)
    if (impl_->velocity_index[i] < 0)
      throw std::runtime_error("RigidBodyDynamics: the joint '" + joint_ids[i].name() +
                               "' is not below the base link '" + base_link.name() + "'");

  for (const Payload& payload : payloads)
  {
    const auto carrier = carriers.find(payload.link);
    if (carrier == carriers.end())
      throw std::runtime_error("RigidBodyDynamics: the payload link '" + payload.link.name() +
                               "' is not below the base link '" + base_link.name() + "'");
    if (carrier->second.joint == 0 || !(payload.mass > 0.0))
      continue;
    Eigen::Isometry3d com_frame{ Eigen::Isometry3d::Identity() };
    com_frame.translation() = payload.center_of_mass;
    model.appendBodyToJoint(
        carrier->second.joint, toInertia(payload.mass, com_frame, payload.inertia), carrier->second.placement);
  }

  impl_->data = pinocchio::Data(model);
}

RigidBodyDynamics::~RigidBodyDynamics() = default;
RigidBodyDynamics::RigidBodyDynamics(RigidBodyDynamics&&) noexcept = default;
RigidBodyDynamics& RigidBodyDynamics::operator=(RigidBodyDynamics&&) noexcept = default;

Eigen::Index RigidBodyDynamics::numJoints() const { return static_cast<Eigen::Index>(impl_->velocity_index.size()); }

const std::vector<tesseract::common::JointId>& RigidBodyDynamics::getJointIds() const { return impl_->joint_ids; }

Eigen::VectorXd RigidBodyDynamics::inverseDynamics(const Eigen::Ref<const Eigen::VectorXd>& q,
                                                   const Eigen::Ref<const Eigen::VectorXd>& v,
                                                   const Eigen::Ref<const Eigen::VectorXd>& a) const
{
  return impl_->fromModel(
      pinocchio::rnea(impl_->model, impl_->data, impl_->toModel(q), impl_->toModel(v), impl_->toModel(a)));
}

std::tuple<Eigen::MatrixXd, Eigen::MatrixXd, Eigen::MatrixXd>
RigidBodyDynamics::inverseDynamicsDerivatives(const Eigen::Ref<const Eigen::VectorXd>& q,
                                              const Eigen::Ref<const Eigen::VectorXd>& v,
                                              const Eigen::Ref<const Eigen::VectorXd>& a) const
{
  auto& data = impl_->data;
  // Pinocchio writes only structurally nonzero entries and the upper triangle of M, in model order.
  data.dtau_dq.setZero();
  data.dtau_dv.setZero();
  data.M.setZero();
  pinocchio::computeRNEADerivatives(impl_->model, data, impl_->toModel(q), impl_->toModel(v), impl_->toModel(a));

  const Eigen::MatrixXd mass = data.M.selfadjointView<Eigen::Upper>();
  const auto& order = impl_->velocity_index;
  return { data.dtau_dq(order, order), data.dtau_dv(order, order), mass(order, order) };
}

Eigen::VectorXd RigidBodyDynamics::gravity(const Eigen::Ref<const Eigen::VectorXd>& q) const
{
  return impl_->fromModel(pinocchio::computeGeneralizedGravity(impl_->model, impl_->data, impl_->toModel(q)));
}

}  // namespace tesseract::time_parameterization
