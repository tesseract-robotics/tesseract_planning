/**
 * @file descartes_profile.h
 * @brief
 *
 * @author Levi Armstrong
 * @date June 18, 2020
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
#ifndef TESSERACT_MOTION_PLANNERS_DESCARTES_DESCARTES_PROFILE_H
#define TESSERACT_MOTION_PLANNERS_DESCARTES_DESCARTES_PROFILE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <memory>
#include <Eigen/Geometry>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/fwd.h>
#include <tesseract/command_language/fwd.h>
#include <tesseract/kinematics/fwd.h>
#include <tesseract/environment/fwd.h>

#include <tesseract/common/profile.h>
#include <descartes_light/core/solver.h>
#include <descartes_light/core/waypoint_sampler.h>
#include <descartes_light/core/edge_evaluator.h>
#include <descartes_light/core/state_evaluator.h>

namespace tesseract::motion_planners
{
template <typename FloatType>
class DescartesCollisionCache;

template <typename FloatType>
class DescartesSolverProfile : public tesseract::common::Profile
{
public:
  using Ptr = std::shared_ptr<DescartesSolverProfile<FloatType>>;
  using ConstPtr = std::shared_ptr<const DescartesSolverProfile<FloatType>>;

  DescartesSolverProfile() : Profile(createKey<DescartesSolverProfile<FloatType>>()) {}

  virtual std::unique_ptr<descartes_light::Solver<FloatType>> create() const = 0;
};

template <typename FloatType>
class DescartesMoveProfile : public tesseract::common::Profile
{
public:
  using Ptr = std::shared_ptr<DescartesMoveProfile<FloatType>>;
  using ConstPtr = std::shared_ptr<const DescartesMoveProfile<FloatType>>;

  DescartesMoveProfile() : Profile(createKey<DescartesMoveProfile<FloatType>>()) {}

  std::shared_ptr<const tesseract::kinematics::KinematicGroup>
  createKinematicGroup(const tesseract::common::ManipulatorInfo& manip_info,
                       const tesseract::environment::Environment& env) const;

  /**
   * @brief Create the waypoint sampler of one move instruction
   * @param collision_cache The solve's collision objects, shared by every waypoint that checks the same way. The
   * planner owns it for the whole solve; keep the objects it returns, never a reference or pointer to the cache itself.
   */
  virtual std::unique_ptr<descartes_light::WaypointSampler<FloatType>>
  createWaypointSampler(const tesseract::command_language::MoveInstructionPoly& move_instruction,
                        const tesseract::common::ManipulatorInfo& composite_manip_info,
                        const std::shared_ptr<const tesseract::environment::Environment>& env,
                        DescartesCollisionCache<FloatType>& collision_cache) const = 0;

  /**
   * @brief Create the evaluator of the edge that ends at one move instruction
   * @param collision_cache The solve's collision objects, shared by every edge that checks the same way. The planner
   * owns it for the whole solve; keep the objects it returns, never a reference or pointer to the cache itself.
   */
  virtual std::unique_ptr<descartes_light::EdgeEvaluator<FloatType>>
  createEdgeEvaluator(const tesseract::command_language::MoveInstructionPoly& move_instruction,
                      const tesseract::common::ManipulatorInfo& composite_manip_info,
                      const std::shared_ptr<const tesseract::environment::Environment>& env,
                      DescartesCollisionCache<FloatType>& collision_cache) const = 0;

  virtual std::unique_ptr<descartes_light::StateEvaluator<FloatType>>
  createStateEvaluator(const tesseract::command_language::MoveInstructionPoly& move_instruction,
                       const tesseract::common::ManipulatorInfo& composite_manip_info,
                       const std::shared_ptr<const tesseract::environment::Environment>& env) const = 0;
};

using DescartesSolverProfileF = DescartesSolverProfile<float>;
using DescartesSolverProfileD = DescartesSolverProfile<double>;

using DescartesMoveProfileF = DescartesMoveProfile<float>;
using DescartesMoveProfileD = DescartesMoveProfile<double>;

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_DESCARTES_DESCARTES_PROFILE_H
