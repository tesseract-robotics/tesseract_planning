/**
 * @file task_composer_plugin_factory_utils.h
 * @brief A task in the pipeline
 *
 * @author Levi Armstrong
 * @date July 29. 2022
 *
 * @copyright Copyright (c) 2023, Levi Armstrong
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
#ifndef TESSERACT_TASK_COMPOSER_TASK_COMPOSER_PLUGIN_FACTORY_UTILS_H
#define TESSERACT_TASK_COMPOSER_TASK_COMPOSER_PLUGIN_FACTORY_UTILS_H

#include <tesseract/task_composer/task_composer_plugin_factory.h>
#include <tesseract/common/property_tree.h>

namespace tesseract::task_composer
{
template <typename TaskType>
class TaskComposerTaskFactory : public TaskComposerNodeFactory
{
public:
  tesseract::common::PropertyTree schema() const override { return TaskType::schema(); }

protected:
  std::unique_ptr<TaskComposerNode> createImpl(const std::string& name,
                                               const tesseract::common::PropertyTree& config,
                                               const TaskComposerPluginFactory& plugin_factory) const override
  {
    YAML::Node yaml = config.toYAML();

    // PropertyTree::toYAML skips a child that is not required and holds no value of its own, which drops the port
    // mappings of a node whose ports in that direction are all optional, such as the outputs of the contact check
    // tasks. Restore them from the validated tree.
    for (const char* key : { "inputs", "outputs" })
    {
      if (static_cast<const YAML::Node&>(yaml)[key])
        continue;

      const tesseract::common::PropertyTree* ports = config.find(key);
      if (ports == nullptr)
        continue;

      YAML::Node mappings = ports->toYAML();
      if (mappings.IsMap() && mappings.size() > 0)
        yaml[key] = mappings;
    }

    return std::make_unique<TaskType>(name, yaml, plugin_factory);
  }
};

template <typename ExecutorType>
class TaskComposerExecutorFactoryImpl : public TaskComposerExecutorFactory
{
public:
  tesseract::common::PropertyTree schema() const override { return ExecutorType::schema(); }

protected:
  std::unique_ptr<TaskComposerExecutor> createImpl(const std::string& name,
                                                   const tesseract::common::PropertyTree& config) const override
  {
    return std::make_unique<ExecutorType>(name, config.toYAML());
  }
};

}  // namespace tesseract::task_composer

#endif  // TESSERACT_TASK_COMPOSER_TASK_COMPOSER_PLUGIN_FACTORY_UTILS_H
