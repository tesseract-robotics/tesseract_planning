/**
 * @file descartes_joint_limits_state_evaluator.h
 * @brief Tesseract Descartes Joint Limits State Evaluator
 *
 * @author Levi Armstrong
 * @date June 25, 2020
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
#ifndef TESSERACT_MOTION_PLANNERS_DESCARTES_JOINT_LIMITS_STATE_EVALUATOR_H
#define TESSERACT_MOTION_PLANNERS_DESCARTES_JOINT_LIMITS_STATE_EVALUATOR_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <descartes_light/core/state_evaluator.h>
#include <Eigen/Core>
#include <memory>
#include <utility>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract::motion_planners
{
/**
 * @brief Rejects a state with any joint outside its position limits
 * @details The ladder graph solver applies it to every sample of a waypoint and prunes the rejected ones before it
 * builds the edges. A valid state adds no cost.
 */
template <typename FloatType>
class DescartesJointLimitsStateEvaluator : public descartes_light::StateEvaluator<FloatType>
{
public:
  using Ptr = std::shared_ptr<DescartesJointLimitsStateEvaluator<FloatType>>;
  using ConstPtr = std::shared_ptr<const DescartesJointLimitsStateEvaluator<FloatType>>;

  /**
   * @brief Constructor
   * @param limits The joint position limits: one row per joint, lower limit in column 0, upper limit in column 1
   * @details The limits are compared in FloatType. Rounding is monotonic, so a value within the double limits stays
   * within the rounded limits.
   */
  explicit DescartesJointLimitsStateEvaluator(const Eigen::Ref<const Eigen::MatrixX2d>& limits);

  /**
   * @brief Check a state against the limits
   * @details A state whose joint count differs from the limits' is rejected. The solver calls this inside an OpenMP
   * loop, where an exception would terminate the process, so a mismatch is not thrown: DescartesMotionPlanner compares
   * numJoints() with the manipulator before it builds the graph and fails the request instead.
   */
  std::pair<bool, FloatType> evaluate(const descartes_light::State<FloatType>& state) const noexcept override;

  /** @brief The number of joints the limits cover */
  Eigen::Index numJoints() const noexcept;

protected:
  Eigen::Matrix<FloatType, Eigen::Dynamic, 2> limits_;
};

using DescartesJointLimitsStateEvaluatorF = DescartesJointLimitsStateEvaluator<float>;
using DescartesJointLimitsStateEvaluatorD = DescartesJointLimitsStateEvaluator<double>;
}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_DESCARTES_JOINT_LIMITS_STATE_EVALUATOR_H
