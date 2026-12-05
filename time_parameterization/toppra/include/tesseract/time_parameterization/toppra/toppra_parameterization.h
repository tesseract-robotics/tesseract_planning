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

#include <tesseract/time_parameterization/time_parameterization.h>

namespace tesseract::time_parameterization
{
/**
 * @brief Time-optimal path parameterization by reachability analysis (TOPP-RA), solved with the toppra library
 * @details The waypoints are interpolated with a cubic spline over their cumulative joint-space chord length, and the
 * fastest motion along that path is found that keeps the joint velocity and acceleration limits and, if set, the
 * speed limits of the tool center point. The motion starts and ends at rest.
 *
 * The parameterization preserves the path: it writes velocity, acceleration and time to the given waypoints and never
 * moves one. It fails when the interpolating spline strays from the straight segments between the waypoints by more
 * than ToppraCompositeProfile::max_path_deviation, which means the waypoints are too sparse to parameterize as given.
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
};

}  // namespace tesseract::time_parameterization

#endif  // TESSERACT_TIME_PARAMETERIZATION_TOPPRA_PARAMETERIZATION_H
