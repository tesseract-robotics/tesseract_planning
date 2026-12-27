/**
 * @file rigid_body_dynamics.h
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
#ifndef TESSERACT_TIME_PARAMETERIZATION_TOPPRA_RIGID_BODY_DYNAMICS_H
#define TESSERACT_TIME_PARAMETERIZATION_TOPPRA_RIGID_BODY_DYNAMICS_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
#include <memory>
#include <tuple>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/types.h>
#include <tesseract/scene_graph/fwd.h>

namespace tesseract::time_parameterization
{
/** @brief A rigid body carried by a link, in addition to the link's own inertia */
struct Payload
{
  /** @brief The link that carries the body */
  tesseract::common::LinkId link;

  /** @brief The mass (kg) */
  double mass{ 0 };

  /** @brief The centre of mass in the frame of the link (m) */
  Eigen::Vector3d center_of_mass{ Eigen::Vector3d::Zero() };

  /** @brief The rotational inertia about the centre of mass, in the axes of the link frame (kg m^2) */
  Eigen::Matrix3d inertia{ Eigen::Matrix3d::Zero() };
};

/**
 * @brief The rigid-body dynamics of a joint group, computed with Pinocchio
 * @details The model is built from the scene graph: every link below the base link of the group contributes its
 * inertia, including tools and loads attached to the environment. The joints of the group move; every other joint
 * keeps the value it has in the given state. Gravity acts along -z of the world frame, expressed in the base link.
 * The base link does not move.
 *
 * Evaluating the dynamics changes internal buffers, so one instance must not be used from two threads at once.
 */
class RigidBodyDynamics
{
public:
  /**
   * @param scene_graph The scene graph of the environment
   * @param state The state of the environment: the placement of the base link and the values of the joints outside
   * the group
   * @param joint_ids The joints of the group, in the order of the joint values
   * @param base_link The base link of the group
   * @param payloads Bodies carried in addition to the links' own inertia
   * @throws std::runtime_error If a joint of the group is not below the base link, or is neither revolute,
   * continuous nor prismatic
   */
  RigidBodyDynamics(const tesseract::scene_graph::SceneGraph& scene_graph,
                    const tesseract::scene_graph::SceneState& state,
                    const std::vector<tesseract::common::JointId>& joint_ids,
                    const tesseract::common::LinkId& base_link,
                    const std::vector<Payload>& payloads = {});
  ~RigidBodyDynamics();
  RigidBodyDynamics(const RigidBodyDynamics&) = delete;
  RigidBodyDynamics& operator=(const RigidBodyDynamics&) = delete;
  RigidBodyDynamics(RigidBodyDynamics&&) noexcept;
  RigidBodyDynamics& operator=(RigidBodyDynamics&&) noexcept;

  /** @brief The number of joints of the group */
  Eigen::Index numJoints() const;

  /** @brief Joint order of the input vectors, output efforts and both axes of each derivative */
  const std::vector<tesseract::common::JointId>& getJointIds() const;

  /**
   * @brief The joint torques (or forces) that produce an acceleration: M(q) a + C(q, v) v + g(q)
   * @param q The joint values
   * @param v The joint velocities
   * @param a The joint accelerations
   * @throws std::length_error If any input has a size other than numJoints().
   */
  Eigen::VectorXd inverseDynamics(const Eigen::Ref<const Eigen::VectorXd>& q,
                                  const Eigen::Ref<const Eigen::VectorXd>& v,
                                  const Eigen::Ref<const Eigen::VectorXd>& a) const;

  /**
   * @brief Analytic partials of inverseDynamics(q, v, a) at a single state
   * @param q Joint positions (rad or m)
   * @param v Joint velocities (rad/s or m/s)
   * @param a Joint accelerations (rad/s^2 or m/s^2)
   * @return (d_tau/d_q, d_tau/d_v, d_tau/d_a). Row i is the torque (Nm) or force (N) of joint i,
   * column j differentiates with respect to joint j. The last matrix is the full symmetric inertia M(q).
   * @throws std::length_error If any input has a size other than numJoints().
   */
  std::tuple<Eigen::MatrixXd, Eigen::MatrixXd, Eigen::MatrixXd>
  inverseDynamicsDerivatives(const Eigen::Ref<const Eigen::VectorXd>& q,
                             const Eigen::Ref<const Eigen::VectorXd>& v,
                             const Eigen::Ref<const Eigen::VectorXd>& a) const;

  /**
   * @brief The joint torques (or forces) that hold the group still against gravity: g(q)
   * @throws std::length_error If the position vector has a size other than numJoints().
   */
  Eigen::VectorXd gravity(const Eigen::Ref<const Eigen::VectorXd>& q) const;

private:
  struct Implementation;
  std::unique_ptr<Implementation> impl_;
};

}  // namespace tesseract::time_parameterization

#endif  // TESSERACT_TIME_PARAMETERIZATION_TOPPRA_RIGID_BODY_DYNAMICS_H
