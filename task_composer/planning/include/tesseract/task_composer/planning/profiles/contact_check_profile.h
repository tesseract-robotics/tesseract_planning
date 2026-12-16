/**
 * @file contact_check_profile.h
 * @brief Contact check trajectory profile
 *
 * @author Levi Armstrong
 * @date August 10. 2020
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
#ifndef TESSERACT_TASK_COMPOSER_CONTACT_CHECK_PROFILE_H
#define TESSERACT_TASK_COMPOSER_CONTACT_CHECK_PROFILE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <memory>
#include <tesseract/task_composer/planning/tesseract_task_composer_planning_nodes_export.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/types.h>
#include <tesseract/common/profile.h>
#include <tesseract/common/fwd.h>

namespace YAML
{
class Node;
}

namespace tesseract::task_composer
{
struct TESSERACT_TASK_COMPOSER_PLANNING_NODES_EXPORT ContactCheckProfile : public tesseract::common::Profile
{
  using Ptr = std::shared_ptr<ContactCheckProfile>;
  using ConstPtr = std::shared_ptr<const ContactCheckProfile>;

  ContactCheckProfile();
  ContactCheckProfile(double longest_valid_segment_length, double contact_distance);
  ContactCheckProfile(const YAML::Node& config, const tesseract::common::ProfilePluginFactory& plugin_factory);

  /** @brief The contact manager config */
  tesseract::collision::ContactManagerConfig contact_manager_config;

  /**
   * @brief The collision check config
   * @details The exit condition defaults to CollisionCheckExitType::FIRST: the check stops at the first invalid step
   * and the contact check tasks report only that one. Set ONE_PER_STEP to get every invalid step.
   */
  tesseract::collision::CollisionCheckConfig collision_check_config;

  /**
   * @brief The length by which the collision margins are reduced for this check, default 0
   * @details A trajectory planned at margin m is validated at max(0, m - margin_relaxation). Margins that are zero or
   * negative are left unchanged. With the default of zero the trajectory is validated at the configured margin. To
   * give a step such as blending a budget while keeping the validated clearance at m, plan at m + r and set
   * margin_relaxation to r.
   */
  double margin_relaxation{ 0 };

  bool operator==(const ContactCheckProfile& rhs) const;
  bool operator!=(const ContactCheckProfile& rhs) const;
};
}  // namespace tesseract::task_composer

#endif  // TESSERACT_TASK_COMPOSER_CONTACT_CHECK_PROFILE_H
