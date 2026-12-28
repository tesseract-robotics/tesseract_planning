/**
 * @file descartes_default_move_profile.h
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
#ifndef TESSERACT_MOTION_PLANNERS_DESCARTES_DESCARTES_DEFAULT_MOVE_PROFILE_H
#define TESSERACT_MOTION_PLANNERS_DESCARTES_DESCARTES_DEFAULT_MOVE_PROFILE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Geometry>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/descartes/profile/descartes_profile.h>
#include <tesseract/motion_planners/descartes/descartes_utils.h>

#include <tesseract/collision/types.h>

namespace tesseract::motion_planners
{
class DescartesVertexEvaluator;

template <typename FloatType>
class DescartesDefaultMoveProfile : public DescartesMoveProfile<FloatType>
{
public:
  using Ptr = std::shared_ptr<DescartesDefaultMoveProfile<FloatType>>;
  using ConstPtr = std::shared_ptr<const DescartesDefaultMoveProfile<FloatType>>;

  DescartesDefaultMoveProfile() = default;

  /** @brief Target pose sampling params */
  bool target_pose_fixed{ true };
  Eigen::Vector3d target_pose_sample_axis{ 0, 0, 1 };
  double target_pose_sample_resolution{ M_PI_2 };
  double target_pose_sample_min{ -M_PI };
  double target_pose_sample_max{ M_PI - M_PI_2 };  // Subtract resolution to avoid duplicate states at -PI and PI

  /** @brief Override the manipulator ik solver */
  std::string manipulator_ik_solver;

  /**
   * @brief Flag to indicate that collisions should not cause failures during state/edge evaluation
   * @details Sometimes it is beneficial to evaluate states and edges based on the distance of states from collision
   * without treating collisions as failures. In the case that the Descartes trajectory is used as a seed for a
   * subsequent planner, such as TrajOpt, the subsequent planner can adjust/optimize individual joint poses such that
   * they become collision-free.
   */
  bool allow_collision{ false };

  /** @brief Flag to apply collision checking during state sampling */
  bool enable_collision{ true };
  tesseract::collision::ContactManagerConfig vertex_contact_manager_config{ 0 };
  tesseract::collision::CollisionCheckConfig vertex_collision_check_config;

  /** @brief Flag to apply collision checking during edge evaluation */
  bool enable_edge_collision{ false };
  tesseract::collision::ContactManagerConfig edge_contact_manager_config{ 0 };
  tesseract::collision::CollisionCheckConfig edge_collision_check_config;

  /**
   * @brief Flag for generating redundant solutions as additional vertices for the planning graph search
   */
  bool use_redundant_joint_solutions{ false };

  /** @brief Flag to produce debug information during planning */
  bool debug{ false };

  std::unique_ptr<descartes_light::WaypointSampler<FloatType>>
  createWaypointSampler(const tesseract::command_language::MoveInstructionPoly& move_instruction,
                        const tesseract::common::ManipulatorInfo& composite_manip_info,
                        const std::shared_ptr<const tesseract::environment::Environment>& env,
                        DescartesCollisionCache<FloatType>& collision_cache) const override;

  std::unique_ptr<descartes_light::EdgeEvaluator<FloatType>>
  createEdgeEvaluator(const tesseract::command_language::MoveInstructionPoly& move_instruction,
                      const tesseract::common::ManipulatorInfo& composite_manip_info,
                      const std::shared_ptr<const tesseract::environment::Environment>& env,
                      DescartesCollisionCache<FloatType>& collision_cache) const override;

  std::unique_ptr<descartes_light::StateEvaluator<FloatType>>
  createStateEvaluator(const tesseract::command_language::MoveInstructionPoly& move_instruction,
                       const tesseract::common::ManipulatorInfo& composite_manip_info,
                       const std::shared_ptr<const tesseract::environment::Environment>& env) const override;

  bool operator==(const DescartesDefaultMoveProfile<FloatType>& rhs) const;
  bool operator!=(const DescartesDefaultMoveProfile<FloatType>& rhs) const;

protected:
  virtual std::unique_ptr<DescartesVertexEvaluator>
  createVertexEvaluator(const tesseract::command_language::MoveInstructionPoly& move_instruction,
                        const std::shared_ptr<const tesseract::kinematics::KinematicGroup>& manip,
                        const std::shared_ptr<const tesseract::environment::Environment>& env) const;

  virtual PoseSamplerFn createPoseSampler(const tesseract::command_language::MoveInstructionPoly& move_instruction,
                                          const std::shared_ptr<const tesseract::kinematics::KinematicGroup>& manip,
                                          const std::shared_ptr<const tesseract::environment::Environment>& env) const;
};

using DescartesDefaultMoveProfileF = DescartesDefaultMoveProfile<float>;
using DescartesDefaultMoveProfileD = DescartesDefaultMoveProfile<double>;
}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_DESCARTES_DESCARTES_DEFAULT_MOVE_PROFILE_H
