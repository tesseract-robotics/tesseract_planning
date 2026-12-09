/**
 * @file descartes_joint_limits_state_evaluator.hpp
 * @brief Tesseract Descartes Joint Limits State Evaluator Implementation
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
#ifndef TESSERACT_MOTION_PLANNERS_DESCARTES_IMPL_JOINT_LIMITS_STATE_EVALUATOR_HPP
#define TESSERACT_MOTION_PLANNERS_DESCARTES_IMPL_JOINT_LIMITS_STATE_EVALUATOR_HPP

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <stdexcept>
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/descartes/descartes_joint_limits_state_evaluator.h>

namespace tesseract::motion_planners
{
template <typename FloatType>
DescartesJointLimitsStateEvaluator<FloatType>::DescartesJointLimitsStateEvaluator(
    const Eigen::Ref<const Eigen::MatrixX2d>& limits)
  : limits_(limits.cast<FloatType>())
{
}

template <typename FloatType>
std::pair<bool, FloatType>
DescartesJointLimitsStateEvaluator<FloatType>::evaluate(const descartes_light::State<FloatType>& state) const
{
  if (state.values.rows() != limits_.rows())
    throw std::runtime_error("DescartesJointLimitsStateEvaluator: state has " + std::to_string(state.values.rows()) +
                             " joints, limits have " + std::to_string(limits_.rows()));

  const bool within_limits =
      (state.values.array() >= limits_.col(0).array()).all() && (state.values.array() <= limits_.col(1).array()).all();
  return { within_limits, static_cast<FloatType>(0.0) };
}

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_DESCARTES_IMPL_JOINT_LIMITS_STATE_EVALUATOR_HPP
