/**
 * @file reduce_blend_task.h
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
#ifndef TESSERACT_TASK_COMPOSER_REDUCE_BLEND_TASK_H
#define TESSERACT_TASK_COMPOSER_REDUCE_BLEND_TASK_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <tesseract/task_composer/planning/tesseract_task_composer_planning_nodes_export.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/task_composer_task.h>
#include <tesseract/motion_planners/simple/blend_ladder.h>

namespace tesseract::task_composer
{
class TaskComposerPluginFactory;

/**
 * @brief Steps the fallback ladder of a blended path down to one rung and blends the path again
 * @details One node per rung, so the ladder unrolls into a static graph with conditional edges (see
 * tesseract::motion_planners::BlendRung):
 *
 * 1. If the validation of the previous rung reported invalid steps ("invalid_indices", written by the contact check
 *    tasks; set the exit condition of their profile to ONE_PER_STEP to get all of them), they are mapped onto the
 *    edges of the polyline through the previous blended program, and those edges are marked as offending. When the
 *    previous rung failed in the time parameterization instead, there are none and the marks of earlier rungs stand.
 * 2. The radii are changed as the rung prescribes and the polyline is blended again, with the sampling options of the
 *    composite BlendPathProfile in this task's namespace (set the namespace to the one of the BlendPathTask).
 * 3. The densified program, the updated ladder state and, for the per-edge rungs, the sample indices at which the
 *    motion comes to rest ("rest_indices", read by the ToppraParameterizationTask) are written.
 *
 * The rung is part of the ladder state, so the state of the last node that ran reports the rung of the result.
 */
class TESSERACT_TASK_COMPOSER_PLANNING_NODES_EXPORT ReduceBlendTask : public TaskComposerTask
{
public:
  // Requried
  /** @brief The planned polyline, as given to the BlendPathTask */
  inline static constexpr char INPUT_PROGRAM_PORT[] = "program";
  /** @brief The blended program of the previous rung, the one that was validated */
  inline static constexpr char INPUT_BLENDED_PROGRAM_PORT[] = "blended_program";
  inline static constexpr char INPUT_PROFILES_PORT[] = "profiles";
  /** @brief The ladder state, input and output */
  inline static constexpr char INOUT_LADDER_PORT[] = "ladder";
  /** @brief The blended program of this rung */
  inline static constexpr char OUTPUT_PROGRAM_PORT[] = "program";

  // Optional
  /** @brief The invalid step indices of the validation of the previous rung */
  inline static constexpr char INPUT_INVALID_INDICES_PORT[] = "invalid_indices";
  /** @brief The sample indices at which the motion comes to rest, for the per-edge rungs */
  inline static constexpr char OUTPUT_REST_INDICES_PORT[] = "rest_indices";

  using Ptr = std::shared_ptr<ReduceBlendTask>;
  using ConstPtr = std::shared_ptr<const ReduceBlendTask>;
  using UPtr = std::unique_ptr<ReduceBlendTask>;
  using ConstUPtr = std::unique_ptr<const ReduceBlendTask>;

  ReduceBlendTask();
  explicit ReduceBlendTask(std::string name,
                           tesseract::motion_planners::BlendRung rung,
                           std::string input_program_key,
                           std::string input_blended_program_key,
                           std::string input_profiles_key,
                           std::string inout_ladder_key,
                           std::string output_program_key,
                           bool conditional = true);
  /** @details The rung is read from the "rung" entry of the config, 1 to 5 */
  explicit ReduceBlendTask(std::string name, const YAML::Node& config, const TaskComposerPluginFactory& plugin_factory);
  ~ReduceBlendTask() override = default;
  ReduceBlendTask(const ReduceBlendTask&) = delete;
  ReduceBlendTask& operator=(const ReduceBlendTask&) = delete;
  ReduceBlendTask(ReduceBlendTask&&) = delete;
  ReduceBlendTask& operator=(ReduceBlendTask&&) = delete;

  /** @brief The rung this node steps to */
  tesseract::motion_planners::BlendRung getRung() const;

  static tesseract::common::PropertyTree schema();
  static const TaskComposerNodePorts& ports();

private:
  tesseract::motion_planners::BlendRung rung_{ tesseract::motion_planners::BlendRung::LOCAL_REDUCE };

  TaskComposerNodeInfo runImpl(TaskComposerContext& context,
                               OptionalTaskComposerExecutor executor = std::nullopt) const override final;
};

}  // namespace tesseract::task_composer

#endif  // TESSERACT_TASK_COMPOSER_REDUCE_BLEND_TASK_H
