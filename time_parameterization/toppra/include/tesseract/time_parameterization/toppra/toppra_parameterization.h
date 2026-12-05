/**
 * @file toppra_parameterization.h
 * @brief Time-optimal path parameterization along the given waypoints, under joint and TCP speed limits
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
#ifndef TESSERACT_TIME_PARAMETERIZATION_TOPPRA_PARAMETERIZATION_H
#define TESSERACT_TIME_PARAMETERIZATION_TOPPRA_PARAMETERIZATION_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/time_parameterization.h>

namespace tesseract::time_parameterization
{
/** @brief What the parameterization found, beyond whether it succeeded */
struct ToppraParameterizationReport
{
  /** @brief True if velocity, acceleration and time were written to the waypoints */
  bool success{ false };

  /**
   * @brief The largest use of any limit along the motion, checked at and between the points where the solver
   * enforces the limits: one means a limit is exactly reached
   */
  double worst_limit_ratio{ 0 };

  /** @brief The limit that is used most */
  std::string worst_limit;

  /** @brief How often the limits were tightened and the problem solved again */
  int tightening_rounds{ 0 };

  /** @brief True if the joint jerk limits were enforced. Only the jerk-limited parameterization enforces them. */
  bool jerk_limited{ false };

  /** @brief The rounds of the sequential quadratic programme of the jerk-limited parameterization, summed over the
   * rounds of tightening */
  int sqp_rounds{ 0 };
  /** @brief The interior-point iterations of the quadratic programmes of the jerk-limited parameterization, summed
   * like sqp_rounds */
  int solver_iterations{ 0 };
};

/**
 * @brief Time-optimal path parameterization by reachability analysis (TOPP-RA), solved with the toppra library
 * @details The waypoints are interpolated with a cubic spline over their cumulative joint-space chord length, and the
 * fastest motion along that path is found that keeps the joint velocity and acceleration limits and, if set, the
 * speed limits of the tool center point. The motion starts and ends at rest.
 *
 * The parameterization preserves the path: it writes velocity, acceleration and time to the given waypoints and never
 * moves one. It fails when the interpolating spline strays from the straight segments between the waypoints by more
 * than ToppraCompositeProfile::max_path_deviation, which means the waypoints are too sparse to parameterize as given.
 *
 * The solver enforces the limits at grid points along the path. Afterwards every limit is checked along the whole
 * motion, also between the grid points, against the limits as given. Where one is used beyond
 * 1 + ToppraCompositeProfile::limit_tolerance, the limits are tightened there and the problem is solved again. If
 * that does not bring the motion within the limits, the parameterization fails.
 */
class ToppraParameterization : public TimeParameterization
{
public:
  ToppraParameterization(std::string name);
  ~ToppraParameterization() override = default;
  ToppraParameterization(const ToppraParameterization&) = delete;
  ToppraParameterization& operator=(const ToppraParameterization&) = delete;
  ToppraParameterization(ToppraParameterization&&) = delete;
  ToppraParameterization& operator=(ToppraParameterization&&) = delete;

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

#endif  // TESSERACT_TIME_PARAMETERIZATION_TOPPRA_PARAMETERIZATION_H
