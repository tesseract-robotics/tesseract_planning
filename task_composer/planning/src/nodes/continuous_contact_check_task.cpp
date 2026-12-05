/**
 * @file continuous_contact_check_task.cpp
 * @brief Continuous collision check trajectory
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

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <tesseract/common/logging.h>

#include <tesseract/common/profile_dictionary.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/state_solver/state_solver.h>
#include <tesseract/environment/environment.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/planning/nodes/continuous_contact_check_task.h>
#include <tesseract/task_composer/planning/profiles/contact_check_profile.h>

#include <tesseract/task_composer/task_composer_context.h>
#include <tesseract/task_composer/task_composer_node_info.h>
#include <tesseract/task_composer/task_composer_data_storage.h>

#include <tesseract/command_language/composite_instruction.h>

#include <tesseract/motion_planners/utils.h>
#include <tesseract/motion_planners/planner_utils.h>

namespace tesseract::task_composer
{
// Requried

// Optional

ContinuousContactCheckTask::ContinuousContactCheckTask()
  : TaskComposerTask("ContinuousContactCheckTask", ContinuousContactCheckTask::ports(), true)
{
}

ContinuousContactCheckTask::ContinuousContactCheckTask(std::string name,
                                                       std::string input_program_key,
                                                       std::string input_environment_key,
                                                       std::string input_profiles_key,
                                                       bool is_conditional)
  : TaskComposerTask(std::move(name), ContinuousContactCheckTask::ports(), is_conditional)
{
  input_port_mappings_.set(INPUT_PROGRAM_PORT, std::move(input_program_key));
  input_port_mappings_.set(INPUT_ENVIRONMENT_PORT, std::move(input_environment_key));
  input_port_mappings_.set(INPUT_PROFILES_PORT, std::move(input_profiles_key));
  setPortMappings(input_port_mappings_, output_port_mappings_);
}

ContinuousContactCheckTask::ContinuousContactCheckTask(std::string name,
                                                       const YAML::Node& config,
                                                       const TaskComposerPluginFactory& /*plugin_factory*/)
  : TaskComposerTask(std::move(name), ContinuousContactCheckTask::ports(), config)
{
}

tesseract::common::PropertyTree ContinuousContactCheckTask::schema() { return TaskComposerTask::schema(ports()); }

const TaskComposerNodePorts& ContinuousContactCheckTask::ports()
{
  static const TaskComposerNodePorts ports = []() {
    TaskComposerNodePorts ports;
    ports.addRequiredInput(INPUT_PROGRAM_PORT);
    ports.addRequiredInput(INPUT_ENVIRONMENT_PORT);
    ports.addRequiredInput(INPUT_PROFILES_PORT);

    ports.addOptionalOutput(OUTPUT_CONTACT_RESULTS_PORT);
    ports.addOptionalOutput(OUTPUT_INVALID_INDICES_PORT);
    return ports;
  }();
  return ports;
}

TaskComposerNodeInfo ContinuousContactCheckTask::runImpl(TaskComposerContext& context,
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

  auto input_data_poly = getData(context, INPUT_PROGRAM_PORT);
  if (input_data_poly.getType() != std::type_index(typeid(tesseract::command_language::CompositeInstruction)))
  {
    info.status_code = 0;
    info.status_message = "Input seed to ContinuousContactCheckTask must be a composite instruction";
    TESSERACT_LOG_ERROR("{}", info.status_message.c_str());
    info.return_value = 0;
    return info;
  }

  // Get Composite Profile
  auto profiles = getData(context, INPUT_PROFILES_PORT).as<std::shared_ptr<tesseract::common::ProfileDictionary>>();
  const auto& ci = input_data_poly.as<tesseract::command_language::CompositeInstruction>();
  auto default_profile = std::make_shared<ContactCheckProfile>();
  default_profile->collision_check_config.type = tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS;
  auto cur_composite_profile = profiles->getProfile<ContactCheckProfile>(ns_, ci.getProfile(ns_), default_profile);

  if (cur_composite_profile->margin_relaxation < 0)
  {
    info.status_message = "ContinuousContactCheckTask: margin_relaxation must be non-negative";
    TESSERACT_LOG_ERROR("{}", info.status_message.c_str());
    return info;
  }

  // Get state solver
  tesseract::common::ManipulatorInfo manip_info = ci.getManipulatorInfo();
  tesseract::kinematics::JointGroup::ConstPtr manip = env->getJointGroup(manip_info.manipulator);
  tesseract::scene_graph::StateSolver::UPtr state_solver = env->getStateSolver();

  tesseract::collision::ContinuousContactManager::Ptr manager = env->getContinuousContactManager();
  manager->setActiveCollisionObjects(manip->getActiveLinkIds());
  manager->applyContactManagerConfig(cur_composite_profile->contact_manager_config);

  // Validate at the planning margin reduced by the profile's relaxation; zero, the default, leaves the margins as
  // configured
  if (cur_composite_profile->margin_relaxation > 0)
    manager->setCollisionMarginData(tesseract::motion_planners::relaxCollisionMarginData(
        manager->getCollisionMarginData(), cur_composite_profile->margin_relaxation));

  std::vector<tesseract::collision::ContactResultMap> contacts;
  tesseract::collision::ContactTrajectoryResults traj_results = tesseract::motion_planners::contactCheckProgram(
      contacts, *manager, *state_solver, ci, cur_composite_profile->collision_check_config);
  info.status_message = traj_results.condensedSummary().str();
  if (traj_results)
  {
    info.status_code = 0;
    TESSERACT_LOG_INFO("{}", info.status_message.c_str());

    // Save space
    for (auto& contact_map : contacts)
      contact_map.shrinkToFit();

    info.data_storage.setData("contact_results", contacts);
    setData(context, OUTPUT_CONTACT_RESULTS_PORT, contacts, false);

    // Every invalid step, in increasing order, so a repair step can act on all of them without a second scan
    std::vector<std::size_t> invalid_indices = tesseract::motion_planners::getInvalidStepIndices(traj_results);
    info.data_storage.setData("invalid_indices", invalid_indices);
    setData(context, OUTPUT_INVALID_INDICES_PORT, std::move(invalid_indices), false);

    info.return_value = 0;
    return info;
  }

  info.color = "green";
  info.status_code = 1;
  TESSERACT_LOG_DEBUG("{}", info.status_message.c_str());
  info.return_value = 1;
  return info;
}

}  // namespace tesseract::task_composer
