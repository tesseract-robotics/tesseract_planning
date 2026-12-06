/**
 * @file continuous_contact_check_task.h
 * @brief Continuous Collision check trajectory task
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
#ifndef TESSERACT_TASK_COMPOSER_CONTINUOUS_CONTACT_CHECK_TASK_H
#define TESSERACT_TASK_COMPOSER_CONTINUOUS_CONTACT_CHECK_TASK_H
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <tesseract/task_composer/planning/tesseract_task_composer_planning_nodes_export.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/task_composer_task.h>
#include <tesseract/task_composer/task_composer_node_info.h>

#include <tesseract/environment/fwd.h>
#include <tesseract/collision/types.h>

namespace tesseract::task_composer
{
class TaskComposerPluginFactory;
class TESSERACT_TASK_COMPOSER_PLANNING_NODES_EXPORT ContinuousContactCheckTask : public TaskComposerTask
{
public:
  // Requried
  inline static constexpr char INPUT_PROGRAM_PORT[] = "program";
  inline static constexpr char INPUT_ENVIRONMENT_PORT[] = "environment";
  inline static constexpr char INPUT_PROFILES_PORT[] = "profiles";

  // Optional
  inline static constexpr char OUTPUT_CONTACT_RESULTS_PORT[] = "contact_results";
  /**
   * @brief The indices of the invalid steps, in increasing order, written when the check fails
   * @details With the profile's default exit condition FIRST only the first invalid step is reported; set
   * ONE_PER_STEP to get every invalid step.
   */
  inline static constexpr char OUTPUT_INVALID_INDICES_PORT[] = "invalid_indices";

  using Ptr = std::shared_ptr<ContinuousContactCheckTask>;
  using ConstPtr = std::shared_ptr<const ContinuousContactCheckTask>;
  using UPtr = std::unique_ptr<ContinuousContactCheckTask>;
  using ConstUPtr = std::unique_ptr<const ContinuousContactCheckTask>;

  ContinuousContactCheckTask();
  explicit ContinuousContactCheckTask(std::string name,
                                      std::string input_program_key,
                                      std::string input_environment_key,
                                      std::string input_profiles_key,
                                      bool conditional = true);
  explicit ContinuousContactCheckTask(std::string name,
                                      const YAML::Node& config,
                                      const TaskComposerPluginFactory& plugin_factory);

  ~ContinuousContactCheckTask() override = default;
  ContinuousContactCheckTask(const ContinuousContactCheckTask&) = delete;
  ContinuousContactCheckTask& operator=(const ContinuousContactCheckTask&) = delete;
  ContinuousContactCheckTask(ContinuousContactCheckTask&&) = delete;
  ContinuousContactCheckTask& operator=(ContinuousContactCheckTask&&) = delete;

  bool operator==(const ContinuousContactCheckTask& rhs) const;
  bool operator!=(const ContinuousContactCheckTask& rhs) const;

  static tesseract::common::PropertyTree schema();
  static const TaskComposerNodePorts& ports();

private:
  TaskComposerNodeInfo runImpl(TaskComposerContext& context,
                               OptionalTaskComposerExecutor executor = std::nullopt) const override final;
};

}  // namespace tesseract::task_composer

#endif  // TESSERACT_TASK_COMPOSER_CONTINUOUS_CONTACT_CHECK_TASK_H
