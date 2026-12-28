/**
 * @file state_collision_validator.h
 * @brief Tesseract OMPL planner OMPL state collision check
 *
 * @author Levi Armstrong
 * @date February 17, 2020
 *
 * @copyright Copyright (c) 2020, Southwest Research Institute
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
#ifndef TESSERACT_MOTION_PLANNERS_OMPL_STATE_COLLISION_VALIDATOR_H
#define TESSERACT_MOTION_PLANNERS_OMPL_STATE_COLLISION_VALIDATOR_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <ompl/base/StateValidityChecker.h>
#include <vector>
#include <memory>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/ompl/types.h>

#include <tesseract/common/types.h>
#include <tesseract/environment/fwd.h>
#include <tesseract/kinematics/fwd.h>
#include <tesseract/collision/fwd.h>
#include <tesseract/collision/per_thread_contact_manager.h>
#include <tesseract/common/collision_margin_data.h>

namespace ompl::base
{
class SpaceInformation;
using SpaceInformationPtr = std::shared_ptr<SpaceInformation>;
}  // namespace ompl::base

namespace tesseract::motion_planners
{
/**
 * @brief Discrete collision check of a single state, and optionally its clearance
 *
 * @par Clearance
 * clearance() is computed only when the validator is built with a clearance_distance > 0. It is the smallest signed
 * workspace distance (m) between an active link and any other collision object, less that pair's validity margin
 * (the default or per-pair collision margin isValid() checks against), saturated at clearance_distance:
 * - a valid state reports how far (m) each pair is beyond its margin, its workspace distance to the margin-inflated
 *   invalid set, and anything at or beyond clearance_distance is reported as clearance_distance;
 * - a state that violates a margin without touching reports gap - margin < 0;
 * - a penetrating state reports -(depth + margin) < 0.
 * So clearance() <= 0 for every state isValid() rejects through contact, and below saturation the value is exact.
 * Saturation makes it a lower bound, so the specs say BOUNDED_APPROXIMATE. It bounds the workspace distance to the
 * invalid set, not a distance in the state space.
 *
 * It is measured on a separate manager cloned from the validity manager: same objects, active links and allowed
 * collisions (pairs the allowed collision matrix or a disabled object excludes are not measured), with every margin
 * raised by clearance_distance. With clearance_distance == 0 (the default) clearance() is OMPL's base
 * StateValidityChecker::clearance() and the specs stay NONE.
 *
 * @par Which validator owns clearance
 * OMPLRealVectorMoveProfile builds a StateCollisionValidator only when its collision check type is DISCRETE or
 * LVS_DISCRETE. With CONTINUOUS or LVS_CONTINUOUS the ContinuousMotionValidator checks collisions, no
 * StateCollisionValidator exists, and nothing computes clearance, so the profile rejects a non-zero
 * clearance_distance with that type (or NONE) instead of ignoring it. A negative or non-finite value is rejected for
 * every type.
 *
 * The profile adds this validator to a CompoundStateValidator, and that compound is the space information's state
 * validity checker. The compound forwards clearance() to the children that compute it (see CompoundStateValidator),
 * so OMPL code that calls `si->getStateValidityChecker()->clearance()` (MaximizeMinClearanceObjective, for one) gets
 * this validator's clearance.
 */
class StateCollisionValidator : public ompl::base::StateValidityChecker
{
public:
  /**
   * @param clearance_distance Reporting distance (m) of clearance(). 0 (the default) leaves clearance() to OMPL's base
   * class; a value > 0 builds the clearance managers.
   * @throws ClearanceDistanceOutOfRangeError if clearance_distance is negative or not finite
   */
  StateCollisionValidator(const ompl::base::SpaceInformationPtr& space_info,
                          const tesseract::environment::Environment& env,
                          std::shared_ptr<const tesseract::kinematics::JointGroup> manip,
                          const tesseract::collision::ContactManagerConfig& contact_manager_config,
                          OMPLStateExtractor extractor,
                          double clearance_distance = 0.0);

  bool isValid(const ompl::base::State* state) const override;

  /**
   * @brief The state's clearance (m), saturated at clearance_distance; see the class description
   * @details Thread safe: each thread measures on its own clone of the clearance manager.
   */
  double clearance(const ompl::base::State* state) const override;

  /** @brief The reporting distance (m) of clearance(); 0 means clearance() is not computed */
  double getClearanceDistance() const;

  /**
   * @brief The one rule for a clearance_distance: finite and >= 0
   * @throws ClearanceDistanceOutOfRangeError otherwise
   */
  static void checkClearanceDistance(double clearance_distance);

private:
  /** @brief The Tesseract Joint Group */
  std::shared_ptr<const tesseract::kinematics::JointGroup> manip_;

  /** @brief A list of active link IDs */
  std::vector<tesseract::common::LinkId> link_ids_;

  /** @brief This will extract an Eigen::VectorXd from the OMPL State */
  OMPLStateExtractor extractor_;

  /**
   * @brief Each thread's own clone of the configured discrete contact manager
   * @details OMPL may check states from several threads at once, and a contact manager is not thread safe.
   */
  std::unique_ptr<tesseract::collision::PerThreadDiscreteContactManager> contact_managers_;

  /** @brief The reporting distance (m) of clearance(); 0 means clearance() is not computed */
  double clearance_distance_{ 0.0 };

  /**
   * @brief Each thread's own clone of the configured manager with its collision margin set to clearance_distance_
   * @details Null when clearance_distance_ is 0.
   */
  std::unique_ptr<tesseract::collision::PerThreadDiscreteContactManager> clearance_managers_;

  /** @brief The validity manager's margins (m), subtracted per pair in clearance(); set only with clearance managers */
  tesseract::common::CollisionMarginData validity_margin_;

  /** @brief Place the active links of @p cm at the state's forward kinematics */
  void setStateTransforms(tesseract::collision::DiscreteContactManager& cm, const ompl::base::State* state) const;
};

}  // namespace tesseract::motion_planners
#endif  // TESSERACT_MOTION_PLANNERS_OMPL_STATE_COLLISION_VALIDATOR_H
