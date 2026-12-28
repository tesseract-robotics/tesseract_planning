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
 * @brief Time a TCP path with one rest-to-rest trapezoidal or triangular KDL profile.
 * @details Each segment is sized by the longer of its translation and rotation times at the scaled speed limits.
 * The tightest linear or angular acceleration bound over all segments determines the acceleration of the single
 * profile. These bounds apply along each straight segment. They do not account for changes of direction at corners
 * or enforce joint limits. Speed and acceleration limits must be finite and positive.
 *
 * The TCP speed is the speed of the TCP relative to the composite's manipulator info working frame, which the joint
 * group may move as well (e.g. a part held by a positioner). The TCP poses of consecutive waypoints are computed in the
 * working frame. Translation follows the chord. A single moving rotary joint on this chain contributes its full turn,
 * including turns beyond pi. With multiple moving rotary joints the shortest rotation is used only if the sum of
 * their absolute displacements is at most pi radians. Otherwise add intermediate joint waypoints. Use dense
 * waypoints where the relative TCP path is curved. Chain joints outside the manipulator's joint group, including
 * mimic joints, hold their current environment values, matching the joint group's forward kinematics,
 * e.g. a positioner parked while the arm works on the part it carries (see RelativeTCPKinematics).
 *
 * Joint velocities and accelerations follow the straight joint-space line between waypoints, for any number of joints:
 * a joint that does not move over a segment has zero velocity and acceleration. The TCP covers each chord in the time
 * the profile gives it, so on a curved relative TCP path, where the TCP travels the longer arc, its speed at a waypoint
 * exceeds the profile speed by the ratio of arc to chord, e.g. 0.04% for 0.1 rad steps about a fixed axis.
 *
 * Each state waypoint must list every group joint exactly once, in the same order throughout the program, with one
 * finite position per joint. The order may differ from the group's order. Velocities and accelerations use the
 * waypoint order. Repeated waypoints share time and dynamics, including the exact profile duration for repeated
 * final waypoints. Invalid waypoints, ambiguous coupled turns, nonfinite dynamics and a failure to advance time
 * on a moving segment cause compute() to return false before writing any timing or dynamics.
 *
 * compute() returns false if the joints move between two waypoints while the TCP does not move relative to the working
 * frame, because such a motion has no TCP path length to time it with.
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
