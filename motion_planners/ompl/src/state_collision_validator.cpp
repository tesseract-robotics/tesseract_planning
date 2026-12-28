/**
 * @file state_collision_validator.cpp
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <ompl/base/SpaceInformation.h>
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/ompl/clearance_errors.h>
#include <tesseract/motion_planners/ompl/utils.h>
#include <tesseract/motion_planners/ompl/state_collision_validator.h>

#include <tesseract/kinematics/joint_group.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/types.h>
#include <tesseract/common/collision_margin_data.h>
#include <tesseract/environment/environment.h>

namespace tesseract::motion_planners
{
StateCollisionValidator::StateCollisionValidator(
    const ompl::base::SpaceInformationPtr& space_info,
    const tesseract::environment::Environment& env,
    std::shared_ptr<const tesseract::kinematics::JointGroup> manip,
    const tesseract::collision::ContactManagerConfig& contact_manager_config,
    OMPLStateExtractor extractor,
    double clearance_distance)
  : StateValidityChecker(space_info)
  , manip_(std::move(manip))
  , link_ids_(manip_->getActiveLinkIds())
  , extractor_(std::move(extractor))
  , clearance_distance_(clearance_distance)
{
  checkClearanceDistance(clearance_distance_);

  std::unique_ptr<tesseract::collision::DiscreteContactManager> contact_manager = env.getDiscreteContactManager();
  contact_manager->setActiveCollisionObjects(link_ids_);
  contact_manager->applyContactManagerConfig(contact_manager_config);

  if (clearance_distance_ > 0.0)
  {
    // Same objects, active links and allowed collisions. Every margin, default and per pair, is the validity margin
    // plus clearance_distance, so the contact test reports each pair whose distance beyond its validity margin is
    // less than clearance_distance
    validity_margin_ = contact_manager->getCollisionMarginData();
    tesseract::common::CollisionMarginData clearance_margin = validity_margin_;
    clearance_margin.incrementMargins(clearance_distance_);

    std::unique_ptr<tesseract::collision::DiscreteContactManager> clearance_manager = contact_manager->clone();
    clearance_manager->setCollisionMarginData(clearance_margin);
    clearance_managers_ =
        std::make_unique<tesseract::collision::PerThreadDiscreteContactManager>(std::move(clearance_manager));
    specs_.clearanceComputationType = ompl::base::StateValidityCheckerSpecs::BOUNDED_APPROXIMATE;
  }

  // Each checking thread gets its own clone of the configured manager
  contact_managers_ =
      std::make_unique<tesseract::collision::PerThreadDiscreteContactManager>(std::move(contact_manager));
}

void StateCollisionValidator::checkClearanceDistance(double clearance_distance)
{
  if (!std::isfinite(clearance_distance) || clearance_distance < 0.0)
    throw ClearanceDistanceOutOfRangeError("clearance_distance must be finite and >= 0, got " +
                                           std::to_string(clearance_distance));
}

void StateCollisionValidator::setStateTransforms(tesseract::collision::DiscreteContactManager& cm,
                                                 const ompl::base::State* state) const
{
  Eigen::Map<Eigen::VectorXd> joints = extractor_(state);
  TESSERACT_THREAD_LOCAL tesseract::common::LinkIdTransformMap link_transforms;
  link_transforms.clear();
  manip_->calcFwdKin(link_transforms, joints);

  cm.setCollisionObjectsTransform(link_ids_, link_transforms);
}

bool StateCollisionValidator::isValid(const ompl::base::State* state) const
{
  tesseract::collision::DiscreteContactManager& cm = contact_managers_->get();
  setStateTransforms(cm, state);

  tesseract::collision::ContactResultMap contact_map;
  cm.contactTest(contact_map, tesseract::collision::ContactTestType::FIRST);

  return contact_map.empty();
}

double StateCollisionValidator::clearance(const ompl::base::State* state) const
{
  if (clearance_managers_ == nullptr)
    return StateValidityChecker::clearance(state);

  tesseract::collision::DiscreteContactManager& cm = clearance_managers_->get();
  setStateTransforms(cm, state);

  // CLOSEST: one result per pair, its smallest distance; every pair within its validity margin plus
  // clearance_distance_ is reported
  tesseract::collision::ContactResultMap contact_map;
  cm.contactTest(contact_map, tesseract::collision::ContactTestType::CLOSEST);

  // Distance beyond the pair's validity margin: <= 0 exactly when isValid() would report this pair
  double distance = clearance_distance_;
  for (const auto& pair : contact_map)
  {
    const double margin = validity_margin_.getCollisionMargin(pair.first);
    for (const auto& result : pair.second)
      distance = std::min(distance, result.distance - margin);
  }

  return distance;
}

double StateCollisionValidator::getClearanceDistance() const { return clearance_distance_; }

}  // namespace tesseract::motion_planners
