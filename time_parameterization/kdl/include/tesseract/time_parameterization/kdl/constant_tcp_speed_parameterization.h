/**
 * @file contant_tcp_speed_parameterization.h
 * @brief Constant Tool Center Point (TCP) speed time parameterization
 *
 * @copyright Copyright (c) 2025, Southwest Research Institute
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

#ifndef TESSERACT_TIME_PARAMETERIZATION_CONSTANT_TCP_SPEED_PARAMETERIZATION_H
#define TESSERACT_TIME_PARAMETERIZATION_CONSTANT_TCP_SPEED_PARAMETERIZATION_H

#include <tesseract/time_parameterization/fwd.h>
#include <tesseract/time_parameterization/time_parameterization.h>

namespace tesseract::time_parameterization
{
/**
 * @brief Time parameterization based on trapazodal profile leveraging KDL
 * @details This was migrated from scan_n_plan_workshop but believe further improvements are needed.
 * - Does this approach ensure it does not violate the kinematic limits?
 *
 * The TCP speed is the speed of the TCP relative to the composite's manipulator info working frame, which the joint
 * group may move as well (e.g. a part held by a positioner). The TCP poses of consecutive waypoints are computed in the
 * working frame and joined by straight lines (KDL::Path_Line): the path follows the chord between waypoints in the
 * working frame, not the joint-space interpolation between them, so waypoints should be dense where the relative TCP
 * path is curved. Joints of the chain from the working frame to the TCP frame that are not in the manipulator's joint
 * group, including mimic joints, hold their current environment values, matching the joint group's forward kinematics,
 * e.g. a positioner parked while the arm works on the part it carries (see RelativeTCPKinematics).
 */
class ConstantTCPSpeedParameterization : public TimeParameterization
{
public:
  explicit ConstantTCPSpeedParameterization(std::string name);
  ~ConstantTCPSpeedParameterization() override = default;
  ConstantTCPSpeedParameterization(const ConstantTCPSpeedParameterization&) = delete;
  ConstantTCPSpeedParameterization& operator=(const ConstantTCPSpeedParameterization&) = delete;
  ConstantTCPSpeedParameterization(ConstantTCPSpeedParameterization&&) = delete;
  ConstantTCPSpeedParameterization& operator=(ConstantTCPSpeedParameterization&&) = delete;

  bool compute(tesseract::command_language::CompositeInstruction& composite_instruction,
               const tesseract::environment::Environment& env,
               const tesseract::common::ProfileDictionary& profiles) const override;
};

}  // namespace tesseract::time_parameterization

#endif
