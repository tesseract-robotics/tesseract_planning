/**
 * @file toppra_parameterization_task.cpp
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <sstream>

#include <tesseract/common/logging.h>

#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/utils.h>
#include <tesseract/environment/environment.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/planning/nodes/toppra_parameterization_task.h>

#include <tesseract/task_composer/task_composer_context.h>
#include <tesseract/task_composer/task_composer_node_info.h>
#include <tesseract/task_composer/task_composer_data_storage.h>

#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/utils.h>

#include <tesseract/time_parameterization/toppra/toppra_parameterization.h>

namespace tesseract::task_composer
{
namespace
{
/** @brief How far the limits are used along the motion, for the status message of the task */
std::string describe(const tesseract::time_parameterization::ToppraParameterizationReport& report)
{
  if (report.worst_limit.empty())
    return "no limit was evaluated";

  std::ostringstream description;
  description << "the " << report.worst_limit << " is used " << report.worst_limit_ratio << " times after "
              << report.tightening_rounds << " rounds of tightening";
  return description.str();
}
}  // namespace

// Requried

ToppraParameterizationTask::ToppraParameterizationTask()
  : TaskComposerTask("ToppraParameterizationTask", ToppraParameterizationTask::ports(), true)
{
}
ToppraParameterizationTask::ToppraParameterizationTask(std::string name,
                                                       std::string input_program_key,
                                                       std::string input_environment_key,
                                                       std::string input_profiles_key,
                                                       std::string output_program_key,
                                                       bool is_conditional)
  : TaskComposerTask(std::move(name), ToppraParameterizationTask::ports(), is_conditional)
{
  input_port_mappings_.set(INOUT_PROGRAM_PORT, std::move(input_program_key));
  input_port_mappings_.set(INPUT_ENVIRONMENT_PORT, std::move(input_environment_key));
  input_port_mappings_.set(INPUT_PROFILES_PORT, std::move(input_profiles_key));
  output_port_mappings_.set(INOUT_PROGRAM_PORT, std::move(output_program_key));
  setPortMappings(input_port_mappings_, output_port_mappings_);
}

ToppraParameterizationTask::ToppraParameterizationTask(std::string name,
                                                       const YAML::Node& config,
                                                       const TaskComposerPluginFactory&)
  : TaskComposerTask(std::move(name), ToppraParameterizationTask::ports(), config)
{
}

tesseract::common::PropertyTree ToppraParameterizationTask::schema() { return TaskComposerTask::schema(ports()); }

const TaskComposerNodePorts& ToppraParameterizationTask::ports()
{
  static const TaskComposerNodePorts ports = []() {
    TaskComposerNodePorts ports;
    ports.addRequiredInput(INOUT_PROGRAM_PORT);
    ports.addRequiredInput(INPUT_ENVIRONMENT_PORT);
    ports.addRequiredInput(INPUT_PROFILES_PORT);

    ports.addRequiredOutput(INOUT_PROGRAM_PORT);
    return ports;
  }();
  return ports;
}

TaskComposerNodeInfo ToppraParameterizationTask::runImpl(TaskComposerContext& context,
                                                         OptionalTaskComposerExecutor /*executor*/) const
{
  TaskComposerNodeInfo info(*this);
  info.return_value = 0;
  info.status_code = 0;

  // --------------------
  // Check that inputs are valid
  // --------------------
  auto env_poly = getData(context, INPUT_ENVIRONMENT_PORT);
  if (env_poly.getType() != std::type_index(typeid(std::shared_ptr<const tesseract::environment::Environment>)))
  {
    info.status_code = 0;
    info.status_message =
        "Input data '" + input_port_mappings_.single(INPUT_ENVIRONMENT_PORT) + "' is not correct type";
    TESSERACT_LOG_ERROR("{}", info.status_message.c_str());
    info.return_value = 0;
    return info;
  }

  auto env = env_poly.as<std::shared_ptr<const tesseract::environment::Environment>>();

  auto input_data_poly = getData(context, INOUT_PROGRAM_PORT);
  if (input_data_poly.getType() != std::type_index(typeid(tesseract::command_language::CompositeInstruction)))
  {
    info.status_message = "Input results to the toppra parameterization must be a composite instruction";
    TESSERACT_LOG_ERROR("{}", info.status_message.c_str());
    return info;
  }
  tesseract::common::AnyPoly original_input_data_poly{ input_data_poly };

  // Get Composite Profile
  auto profiles = getData(context, INPUT_PROFILES_PORT).as<std::shared_ptr<tesseract::common::ProfileDictionary>>();

  auto& ci = input_data_poly.as<tesseract::command_language::CompositeInstruction>();
  if (ci.getMoveInstructionCount() == 0)
  {
    // If the output key is not the same as the input key the output data should be assigned the input data for error
    // branching
    if (output_port_mappings_.single(INOUT_PROGRAM_PORT) != input_port_mappings_.single(INOUT_PROGRAM_PORT))
      setData(context, INOUT_PROGRAM_PORT, original_input_data_poly);

    info.color = "green";
    info.status_code = 1;
    info.status_message = "The toppra parameterization found no MoveInstructions to process";
    info.return_value = 1;
    TESSERACT_LOG_WARN("{}", info.status_message.c_str());
    return info;
  }

  // Copy the Composite before passing in because the solver writes to it
  tesseract::command_language::CompositeInstruction copy_ci(ci);

  // Solve using parameters
  const tesseract::time_parameterization::ToppraParameterization solver(ns_);
  const tesseract::time_parameterization::ToppraParameterizationReport report =
      solver.computeWithReport(copy_ci, *env, *profiles);
  if (!report.success)
  {
    // If the output key is not the same as the input key the output data should be assigned the input data for error
    // branching
    if (output_port_mappings_.single(INOUT_PROGRAM_PORT) != input_port_mappings_.single(INOUT_PROGRAM_PORT))
      setData(context, INOUT_PROGRAM_PORT, original_input_data_poly);

    info.status_message = "Failed to perform the toppra parameterization for process input: " + ci.getDescription() +
                          "; " + describe(report);
    TESSERACT_LOG_INFO("{}", info.status_message.c_str());
    return info;
  }

  setData(context, INOUT_PROGRAM_PORT, copy_ci);

  info.color = "green";
  info.status_code = 1;
  info.status_message = "Successful; " + describe(report);
  info.return_value = 1;
  TESSERACT_LOG_DEBUG("The toppra parameterization succeeded");
  return info;
}

}  // namespace tesseract::task_composer
