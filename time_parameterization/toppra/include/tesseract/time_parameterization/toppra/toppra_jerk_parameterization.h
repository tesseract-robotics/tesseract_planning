/**
 * @file toppra_jerk_parameterization.h
 * @brief Jerk-limited time-optimal path parameterization along the given waypoints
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

#ifndef TESSERACT_TIME_PARAMETERIZATION_TOPPRA_JERK_PARAMETERIZATION_H
#define TESSERACT_TIME_PARAMETERIZATION_TOPPRA_JERK_PARAMETERIZATION_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/time_parameterization.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization.h>

namespace tesseract::time_parameterization
{
/**
 * @brief Jerk-limited time-optimal path parameterization along the given waypoints
 * @details The second backend behind ToppraCompositeProfile. The waypoints are interpolated with a quintic spline
 * over their cumulative joint-space chord length, so that the third derivative of the path is continuous, and the
 * fastest motion along that path is found that keeps the joint velocity, acceleration and jerk limits and, if set,
 * the limits of the tool center point. Like ToppraParameterization it preserves the path.
 *
 * The squared path velocity is a cubic B-spline over the grid. It is found by a sequence of convex quadratic
 * programmes (solveJerkSqp), warm-started from the acceleration-limited solution of toppra. Afterwards every limit,
 * jerk included, is checked along the whole motion and tightened where it is exceeded, as in ToppraParameterization.
 *
 * Jerk is enforced only where it can bind: if the jerk-to-acceleration limit ratio of every joint reaches
 * ToppraCompositeProfile::jerk_binding_ratio, or no joint has a finite jerk limit, the result is that of
 * ToppraParameterization and the report says that jerk was not limited.
 *
 * The motion leaves its first waypoint and reaches its last at zero path acceleration and at a creep speed along the
 * path of sqrt(1e-3) rad/s, in units of joint-space path length, where the jerk limit is singular. Both are written
 * at rest.
 */
class ToppraJerkParameterization : public TimeParameterization
{
public:
  ToppraJerkParameterization(std::string name);
  ~ToppraJerkParameterization() override = default;
  ToppraJerkParameterization(const ToppraJerkParameterization&) = delete;
  ToppraJerkParameterization& operator=(const ToppraJerkParameterization&) = delete;
  ToppraJerkParameterization(ToppraJerkParameterization&&) = delete;
  ToppraJerkParameterization& operator=(ToppraJerkParameterization&&) = delete;

  bool compute(tesseract::command_language::CompositeInstruction& composite_instruction,
               const tesseract::environment::Environment& env,
               const tesseract::common::ProfileDictionary& profiles) const override;

  /** @brief As compute, and reports how far the limits are used along the resulting motion */
  ToppraParameterizationReport
  computeWithReport(tesseract::command_language::CompositeInstruction& composite_instruction,
                    const tesseract::environment::Environment& env,
                    const tesseract::common::ProfileDictionary& profiles) const;
};

}  // namespace tesseract::time_parameterization

#endif  // TESSERACT_TIME_PARAMETERIZATION_TOPPRA_JERK_PARAMETERIZATION_H
