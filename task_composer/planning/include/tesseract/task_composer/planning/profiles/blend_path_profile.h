/**
 * @file blend_path_profile.h
 * @brief Profile for blending the corners of a joint-space path and for the fallback ladder of the blended path
 *
 * @author Jelle Feringa
 * @date December 5, 2026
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
#ifndef TESSERACT_TASK_COMPOSER_BLEND_PATH_PROFILE_H
#define TESSERACT_TASK_COMPOSER_BLEND_PATH_PROFILE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <memory>
#include <string>
#include <Eigen/Core>
#include <tesseract/task_composer/planning/tesseract_task_composer_planning_nodes_export.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/profile.h>
#include <tesseract/common/fwd.h>
#include <tesseract/command_language/fwd.h>
#include <tesseract/motion_planners/simple/blend_ladder.h>
#include <tesseract/motion_planners/simple/corner_blending.h>

namespace YAML
{
class Node;
}

namespace tesseract::task_composer
{
/**
 * @brief Profile for blending the corners of a joint-space path
 * @details Looked up twice. The profile of each move instruction gives the blend radius at its waypoint, in the manner
 * of a zone; the profile of the composite gives how the blended path is sampled and how the fallback ladder shrinks
 * the radii.
 */
struct TESSERACT_TASK_COMPOSER_PLANNING_NODES_EXPORT BlendPathProfile : public tesseract::common::Profile
{
  using Ptr = std::shared_ptr<BlendPathProfile>;
  using ConstPtr = std::shared_ptr<const BlendPathProfile>;

  BlendPathProfile();
  BlendPathProfile(const YAML::Node& config, const tesseract::common::ProfilePluginFactory& plugin_factory);

  /**
   * @brief Move profile: the blend radius at the waypoint (joint-space distance), default 0.1
   * @details The path deviates from the polyline by at most this distance near the waypoint. Zero passes through the
   * waypoint. It is clamped to half of each adjacent edge.
   */
  double radius{ 0.1 };

  /** @brief Composite profile: how the blended path is sampled */
  tesseract::motion_planners::CornerBlendOptions blend_options;

  /** @brief Composite profile: how the fallback ladder shrinks the radii */
  tesseract::motion_planners::BlendLadderOptions ladder_options;

  bool operator==(const BlendPathProfile& rhs) const;
  bool operator!=(const BlendPathProfile& rhs) const;
};

/**
 * @brief The blend radius of each move instruction of a program, from its move profile
 * @param program The program
 * @param profiles The profile dictionary
 * @param ns The namespace the profiles are looked up in
 * @return One radius per move instruction, in the order of flatten(moveFilter)
 */
TESSERACT_TASK_COMPOSER_PLANNING_NODES_EXPORT Eigen::VectorXd
getBlendRadii(const tesseract::command_language::CompositeInstruction& program,
              const tesseract::common::ProfileDictionary& profiles,
              const std::string& ns);

/** @brief The composite profile of a program, the default profile when there is none */
TESSERACT_TASK_COMPOSER_PLANNING_NODES_EXPORT BlendPathProfile::ConstPtr
getBlendCompositeProfile(const tesseract::command_language::CompositeInstruction& program,
                         const tesseract::common::ProfileDictionary& profiles,
                         const std::string& ns);

}  // namespace tesseract::task_composer

#endif  // TESSERACT_TASK_COMPOSER_BLEND_PATH_PROFILE_H
