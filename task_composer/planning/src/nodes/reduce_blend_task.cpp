/**
 * @file reduce_blend_task.cpp
 * @brief Task that steps the fallback ladder of a blended path down to one rung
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
#include <algorithm>
#include <yaml-cpp/yaml.h>
#include <tesseract/common/logging.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/property_tree.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/planning/nodes/reduce_blend_task.h>
#include <tesseract/task_composer/planning/profiles/blend_path_profile.h>

#include <tesseract/task_composer/task_composer_context.h>
#include <tesseract/task_composer/task_composer_node_info.h>
#include <tesseract/task_composer/task_composer_data_storage.h>

#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/motion_planners/simple/corner_blending.h>

namespace tesseract::task_composer
{
using tesseract::motion_planners::BlendLadderState;
using tesseract::motion_planners::BlendRung;

ReduceBlendTask::ReduceBlendTask() : TaskComposerTask("ReduceBlendTask", ReduceBlendTask::ports(), true) {}
ReduceBlendTask::ReduceBlendTask(std::string name,
                                 BlendRung rung,
                                 std::string input_program_key,
                                 std::string input_blended_program_key,
                                 std::string input_profiles_key,
                                 std::string inout_ladder_key,
                                 std::string output_program_key,
                                 bool conditional)
  : TaskComposerTask(std::move(name), ReduceBlendTask::ports(), conditional), rung_(rung)
{
  input_port_mappings_.set(INPUT_PROGRAM_PORT, std::move(input_program_key));
  input_port_mappings_.set(INPUT_BLENDED_PROGRAM_PORT, std::move(input_blended_program_key));
  input_port_mappings_.set(INPUT_PROFILES_PORT, std::move(input_profiles_key));
  input_port_mappings_.set(INOUT_LADDER_PORT, inout_ladder_key);
  output_port_mappings_.set(OUTPUT_PROGRAM_PORT, std::move(output_program_key));
  output_port_mappings_.set(INOUT_LADDER_PORT, std::move(inout_ladder_key));
  setPortMappings(input_port_mappings_, output_port_mappings_);
}

ReduceBlendTask::ReduceBlendTask(std::string name,
                                 const YAML::Node& config,
                                 const TaskComposerPluginFactory& /*plugin_factory*/)
  : TaskComposerTask(std::move(name), ReduceBlendTask::ports(), config)
{
  YAML::Node n = config["rung"];
  if (!n)
    throw std::runtime_error("ReduceBlendTask, config is missing the 'rung' entry");

  const int rung = n.as<int>();
  if (rung < static_cast<int>(BlendRung::LOCAL_REDUCE) || rung > static_cast<int>(BlendRung::PER_EDGE_GLOBAL))
    throw std::runtime_error("ReduceBlendTask, 'rung' must be from 1 to 5");
  rung_ = static_cast<BlendRung>(rung);
}

BlendRung ReduceBlendTask::getRung() const { return rung_; }

tesseract::common::PropertyTree ReduceBlendTask::schema()
{
  using namespace tesseract::common;
  // clang-format off
  return PropertyTreeBuilder()
      .attribute(property_attribute::TYPE, property_type::CONTAINER)
      .compose(TaskComposerTask::schema(ReduceBlendTask::ports()))
      .int32("rung").required().minimum(1).maximum(5)
        .doc("The rung of the fallback ladder: 1 local reduce, 2 local minimum, 3 global minimum, "
             "4 per-edge local, 5 per-edge global").done()
      .build();
  // clang-format on
}

const TaskComposerNodePorts& ReduceBlendTask::ports()
{
  static const TaskComposerNodePorts ports = []() {
    TaskComposerNodePorts ports;
    ports.addRequiredInput(INPUT_PROGRAM_PORT);
    ports.addRequiredInput(INPUT_BLENDED_PROGRAM_PORT);
    ports.addRequiredInput(INPUT_PROFILES_PORT);
    ports.addRequiredInput(INOUT_LADDER_PORT);
    ports.addOptionalInput(INPUT_INVALID_INDICES_PORT);

    ports.addRequiredOutput(OUTPUT_PROGRAM_PORT);
    ports.addRequiredOutput(INOUT_LADDER_PORT);
    ports.addOptionalOutput(OUTPUT_REST_INDICES_PORT);
    return ports;
  }();
  return ports;
}

TaskComposerNodeInfo ReduceBlendTask::runImpl(TaskComposerContext& context,
                                              OptionalTaskComposerExecutor /*executor*/) const
{
  TaskComposerNodeInfo info(*this);
  info.return_value = 0;
  info.status_code = 0;

  auto program_poly = getData(context, INPUT_PROGRAM_PORT);
  auto blended_poly = getData(context, INPUT_BLENDED_PROGRAM_PORT);
  if (program_poly.getType() != std::type_index(typeid(tesseract::command_language::CompositeInstruction)) ||
      blended_poly.getType() != std::type_index(typeid(tesseract::command_language::CompositeInstruction)))
  {
    info.status_message = "ReduceBlendTask: the program and the blended program must be composite instructions";
    TESSERACT_LOG_ERROR("{}", info.status_message.c_str());
    return info;
  }

  auto ladder_poly = getData(context, INOUT_LADDER_PORT);
  if (ladder_poly.getType() != std::type_index(typeid(BlendLadderState)))
  {
    info.status_message = "ReduceBlendTask: the ladder state is missing or of the wrong type; it is written by the "
                          "BlendPathTask";
    TESSERACT_LOG_ERROR("{}", info.status_message.c_str());
    return info;
  }

  auto profiles = getData(context, INPUT_PROFILES_PORT).as<std::shared_ptr<tesseract::common::ProfileDictionary>>();
  const auto& program = program_poly.as<tesseract::command_language::CompositeInstruction>();
  const auto& previous = blended_poly.as<tesseract::command_language::CompositeInstruction>();
  BlendLadderState state = ladder_poly.as<BlendLadderState>();

  try
  {
    // Where the previous rung failed validation: the edges holding its invalid samples
    std::size_t num_invalid{ 0 };
    auto invalid_poly = getData(context, INPUT_INVALID_INDICES_PORT, false);
    if (!invalid_poly.isNull())
    {
      if (invalid_poly.getType() != std::type_index(typeid(std::vector<std::size_t>)))
        throw std::invalid_argument("the invalid indices must be a std::vector<std::size_t>");

      const auto& invalid = invalid_poly.as<std::vector<std::size_t>>();
      num_invalid = invalid.size();
      tesseract::motion_planners::markOffendingEdges(
          state, tesseract::motion_planners::getBlendedWaypointIndices(program, previous), invalid);
    }

    // Step down and blend again
    const BlendPathProfile::ConstPtr composite_profile = getBlendCompositeProfile(program, *profiles, ns_);
    const tesseract::motion_planners::BlendRungPlan plan =
        tesseract::motion_planners::stepBlendLadder(state, rung_, composite_profile->ladder_options);
    tesseract::command_language::CompositeInstruction blended =
        tesseract::motion_planners::blendCorners(program, plan.radii, composite_profile->blend_options);

    // The samples at which the motion comes to rest, apart from the two ends which always are
    std::vector<std::size_t> rest_indices;
    const std::vector<std::size_t> waypoint_indices =
        tesseract::motion_planners::getBlendedWaypointIndices(program, blended);
    for (std::size_t i = 1; i + 1 < waypoint_indices.size(); ++i)
      if (plan.rest[i])
        rest_indices.push_back(waypoint_indices[i]);

    const auto num_offending = std::count(state.offending_edges.begin(), state.offending_edges.end(), true);
    info.status_message = "Rung " + std::to_string(static_cast<int>(rung_)) + " (" +
                          tesseract::motion_planners::toString(rung_) + "): " + std::to_string(num_invalid) +
                          " invalid steps reported, " + std::to_string(num_offending) + " of " +
                          std::to_string(state.offending_edges.size()) + " edges offending, " +
                          std::to_string(rest_indices.size()) + " stops";

    setData(context, OUTPUT_PROGRAM_PORT, std::move(blended));
    setData(context, OUTPUT_REST_INDICES_PORT, std::move(rest_indices), false);
    info.data_storage.setData("ladder", state);
    setData(context, INOUT_LADDER_PORT, std::move(state));
  }
  catch (const std::exception& e)
  {
    info.status_message = std::string("ReduceBlendTask: ") + e.what();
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
