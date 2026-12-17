/**
 * @file toppra_parameterization_task.h
 * @brief Time-optimal path parameterization with the toppra backend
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
#ifndef TESSERACT_TASK_COMPOSER_TOPPRA_PARAMETERIZATION_TASK_H
#define TESSERACT_TASK_COMPOSER_TOPPRA_PARAMETERIZATION_TASK_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <tesseract/task_composer/planning/tesseract_task_composer_planning_nodes_export.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/task_composer_task.h>
#include <tesseract/task_composer/task_composer_node_info.h>

namespace tesseract::task_composer
{
class TaskComposerPluginFactory;

/**
 * @brief Writes velocity, acceleration and time to the waypoints of a program with ToppraParameterization
 * @details The status message of the task states how far the limits are used along the resulting motion.
 *
 * With the optional input "rest_indices", indices into the flattened move instructions, the motion comes to rest at
 * each of them: the program is parameterized piece by piece between them, each piece from rest to rest, and the times
 * are joined. The fallback ladder of a blended path uses this for its per-edge rungs.
 */
class TESSERACT_TASK_COMPOSER_PLANNING_NODES_EXPORT ToppraParameterizationTask : public TaskComposerTask
{
public:
  // Requried
  inline static constexpr char INOUT_PROGRAM_PORT[] = "program";
  inline static constexpr char INPUT_ENVIRONMENT_PORT[] = "environment";
  inline static constexpr char INPUT_PROFILES_PORT[] = "profiles";

  // Optional
  /** @brief Indices of move instructions, in the flattened program, at which the motion comes to rest */
  inline static constexpr char INPUT_REST_INDICES_PORT[] = "rest_indices";

  using Ptr = std::shared_ptr<ToppraParameterizationTask>;
  using ConstPtr = std::shared_ptr<const ToppraParameterizationTask>;
  using UPtr = std::unique_ptr<ToppraParameterizationTask>;
  using ConstUPtr = std::unique_ptr<const ToppraParameterizationTask>;

  ToppraParameterizationTask();
  explicit ToppraParameterizationTask(std::string name,
                                      std::string input_program_key,
                                      std::string input_environment_key,
                                      std::string input_profiles_key,
                                      std::string output_program_key,
                                      bool conditional = true);
  explicit ToppraParameterizationTask(std::string name,
                                      const YAML::Node& config,
                                      const TaskComposerPluginFactory& /*plugin_factory*/);
  ~ToppraParameterizationTask() override = default;
  ToppraParameterizationTask(const ToppraParameterizationTask&) = delete;
  ToppraParameterizationTask& operator=(const ToppraParameterizationTask&) = delete;
  ToppraParameterizationTask(ToppraParameterizationTask&&) = delete;
  ToppraParameterizationTask& operator=(ToppraParameterizationTask&&) = delete;

  static tesseract::common::PropertyTree schema();
  static const TaskComposerNodePorts& ports();

private:
  TaskComposerNodeInfo runImpl(TaskComposerContext& context,
                               OptionalTaskComposerExecutor executor = std::nullopt) const override final;
};

}  // namespace tesseract::task_composer

#endif  // TESSERACT_TASK_COMPOSER_TOPPRA_PARAMETERIZATION_TASK_H
