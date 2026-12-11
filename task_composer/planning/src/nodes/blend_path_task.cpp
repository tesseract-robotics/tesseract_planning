/**
 * @file blend_path_task.cpp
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

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <tesseract/common/logging.h>
#include <tesseract/common/profile_dictionary.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/planning/nodes/blend_path_task.h>
#include <tesseract/task_composer/planning/profiles/blend_path_profile.h>

#include <tesseract/task_composer/task_composer_context.h>
#include <tesseract/task_composer/task_composer_node_info.h>
#include <tesseract/task_composer/task_composer_data_storage.h>

#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/motion_planners/simple/blend_ladder.h>
#include <tesseract/motion_planners/simple/corner_blending.h>

namespace tesseract::task_composer
{
BlendPathTask::BlendPathTask() : TaskComposerTask("BlendPathTask", BlendPathTask::ports(), true) {}
BlendPathTask::BlendPathTask(std::string name,
                             std::string input_program_key,
                             std::string input_profiles_key,
                             std::string output_program_key,
                             bool conditional)
  : TaskComposerTask(std::move(name), BlendPathTask::ports(), conditional)
{
  input_port_mappings_.set(INOUT_PROGRAM_PORT, std::move(input_program_key));
  input_port_mappings_.set(INPUT_PROFILES_PORT, std::move(input_profiles_key));
  output_port_mappings_.set(INOUT_PROGRAM_PORT, std::move(output_program_key));
  setPortMappings(input_port_mappings_, output_port_mappings_);
}

BlendPathTask::BlendPathTask(std::string name,
                             const YAML::Node& config,
                             const TaskComposerPluginFactory& /*plugin_factory*/)
  : TaskComposerTask(std::move(name), BlendPathTask::ports(), config)
{
}

tesseract::common::PropertyTree BlendPathTask::schema() { return TaskComposerTask::schema(ports()); }

const TaskComposerNodePorts& BlendPathTask::ports()
{
  static const TaskComposerNodePorts ports = []() {
    TaskComposerNodePorts ports;
    ports.addRequiredInput(INOUT_PROGRAM_PORT);
    ports.addRequiredInput(INPUT_PROFILES_PORT);

    ports.addRequiredOutput(INOUT_PROGRAM_PORT);
    ports.addOptionalOutput(OUTPUT_LADDER_PORT);
    return ports;
  }();
  return ports;
}

TaskComposerNodeInfo BlendPathTask::runImpl(TaskComposerContext& context,
                                            OptionalTaskComposerExecutor /*executor*/) const
{
  TaskComposerNodeInfo info(*this);
  info.return_value = 0;
  info.status_code = 0;

  auto input_data_poly = getData(context, INOUT_PROGRAM_PORT);
  if (input_data_poly.getType() != std::type_index(typeid(tesseract::command_language::CompositeInstruction)))
  {
    info.status_message = "Input to BlendPathTask must be a composite instruction";
    TESSERACT_LOG_ERROR("{}", info.status_message.c_str());
    return info;
  }

  auto profiles = getData(context, INPUT_PROFILES_PORT).as<std::shared_ptr<tesseract::common::ProfileDictionary>>();
  const auto& ci = input_data_poly.as<tesseract::command_language::CompositeInstruction>();

  try
  {
    const Eigen::VectorXd radii = getBlendRadii(ci, *profiles, ns_);
    const BlendPathProfile::ConstPtr composite_profile = getBlendCompositeProfile(ci, *profiles, ns_);
    tesseract::command_language::CompositeInstruction blended =
        tesseract::motion_planners::blendCorners(ci, radii, composite_profile->blend_options);

    if (radii.size() > 0)
      setData(context,
              OUTPUT_LADDER_PORT,
              tesseract::motion_planners::initBlendLadder(tesseract::motion_planners::getJointPolyline(ci), radii),
              false);

    info.status_message = "Blended " + std::to_string(radii.size()) + " waypoints into " +
                          std::to_string(blended.getMoveInstructionCount()) + " samples";
    setData(context, INOUT_PROGRAM_PORT, std::move(blended));
  }
  catch (const std::exception& e)
  {
    info.status_message = std::string("BlendPathTask: ") + e.what();
    TESSERACT_LOG_ERROR("{}", info.status_message.c_str());
    return info;
  }

  info.color = "green";
  info.status_code = 1;
  info.return_value = 1;
  TESSERACT_LOG_DEBUG("{}", info.status_message.c_str());
  return info;
}

}  // namespace tesseract::task_composer
