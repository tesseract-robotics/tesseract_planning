/**
 * @file blend_path_task.h
 * @brief Task that blends the corners of a joint-space path and returns it as a densified program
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
#ifndef TESSERACT_TASK_COMPOSER_BLEND_PATH_TASK_H
#define TESSERACT_TASK_COMPOSER_BLEND_PATH_TASK_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <tesseract/task_composer/planning/tesseract_task_composer_planning_nodes_export.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/task_composer_task.h>

namespace tesseract::task_composer
{
class TaskComposerPluginFactory;

/**
 * @brief Blends the corners of a joint-space path
 * @details A thin node around tesseract::motion_planners::blendCorners. The radius at each waypoint comes from the
 * BlendPathProfile of its move instruction, the sampling options from the one of the composite. The output is an
 * ordinary densified program whose waypoints lie on the blended curve, so any downstream task consumes it unchanged.
 * Every move instruction must hold a joint or state waypoint; a time parameterization needs state waypoints.
 *
 * The optional output "ladder" receives the tesseract::motion_planners::BlendLadderState at rung 0, which the
 * ReduceBlendTask nodes of a fallback ladder continue from and which reports the rung of the result.
 */
class TESSERACT_TASK_COMPOSER_PLANNING_NODES_EXPORT BlendPathTask : public TaskComposerTask
{
public:
  // Requried
  inline static constexpr char INOUT_PROGRAM_PORT[] = "program";
  inline static constexpr char INPUT_PROFILES_PORT[] = "profiles";

  // Optional
  inline static constexpr char OUTPUT_LADDER_PORT[] = "ladder";

  using Ptr = std::shared_ptr<BlendPathTask>;
  using ConstPtr = std::shared_ptr<const BlendPathTask>;
  using UPtr = std::unique_ptr<BlendPathTask>;
  using ConstUPtr = std::unique_ptr<const BlendPathTask>;

  BlendPathTask();
  explicit BlendPathTask(std::string name,
                         std::string input_program_key,
                         std::string input_profiles_key,
                         std::string output_program_key,
                         bool conditional = true);
  explicit BlendPathTask(std::string name, const YAML::Node& config, const TaskComposerPluginFactory& plugin_factory);
  ~BlendPathTask() override = default;
  BlendPathTask(const BlendPathTask&) = delete;
  BlendPathTask& operator=(const BlendPathTask&) = delete;
  BlendPathTask(BlendPathTask&&) = delete;
  BlendPathTask& operator=(BlendPathTask&&) = delete;

  static tesseract::common::PropertyTree schema();
  static const TaskComposerNodePorts& ports();

private:
  TaskComposerNodeInfo runImpl(TaskComposerContext& context,
                               OptionalTaskComposerExecutor executor = std::nullopt) const override final;
};

}  // namespace tesseract::task_composer

#endif  // TESSERACT_TASK_COMPOSER_BLEND_PATH_TASK_H
