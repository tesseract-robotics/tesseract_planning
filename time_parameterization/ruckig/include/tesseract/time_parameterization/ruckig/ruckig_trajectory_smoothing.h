/**
 * @file ruckig_trajectory_smoothing.h
 * @brief Leveraging Ruckig to smooth trajectory
 *
 * @author Levi Armstrong
 * @date July 27, 2022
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

#ifndef TESSERACT_TIME_PARAMETERIZATION_RUCKIG_TRAJECTORY_SMOOTHING_H
#define TESSERACT_TIME_PARAMETERIZATION_RUCKIG_TRAJECTORY_SMOOTHING_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/fwd.h>
#include <tesseract/time_parameterization/time_parameterization.h>

namespace tesseract::time_parameterization
{
class RuckigTrajectorySmoothing : public TimeParameterization
{
public:
  RuckigTrajectorySmoothing(std::string name);
  ~RuckigTrajectorySmoothing() override = default;
  RuckigTrajectorySmoothing(const RuckigTrajectorySmoothing&) = delete;
  RuckigTrajectorySmoothing& operator=(const RuckigTrajectorySmoothing&) = delete;
  RuckigTrajectorySmoothing(RuckigTrajectorySmoothing&&) = delete;
  RuckigTrajectorySmoothing& operator=(RuckigTrajectorySmoothing&&) = delete;

  /**
   * @brief Check each segment of the program with Ruckig and stretch the segments that fail
   * @details A segment passes if Ruckig reaches its end state from its start state within the limits in exactly the
   * segment's duration. A stretched waypoint's state is scaled as a time scaling scales it, velocity by 1 / f and
   * acceleration by 1 / f^2, with the larger factor f of its two segments. Waypoint velocities and accelerations are
   * first clamped into the limits in use, which changes a state beyond them without reporting it, so the program must
   * be timed against the same limits. Ruckig plans each segment to these limits, scaled by the profile's factors, so a
   * program timed below them, by lower factors or tighter limits in the stage that timed it, can reach them between its
   * waypoints: time it with the same limits, factors and move profiles. A move whose profile name selects a
   * RuckigTrajectorySmoothingMoveProfile in this stage's namespace scales the limits of the segment into its waypoint
   * by that profile's factors instead of the composite profile's; each waypoint's state is checked against the limits
   * of both its segments. With upsample_dt set, samples of each segment's Ruckig trajectory are inserted between the
   * waypoints. Each is a copy of the move it precedes, placed directly before it (after any non-move instruction, in
   * that move's composite), with a new UUID, no effort, and as parent UUID that move's parent UUID, or that move's UUID
   * when it has none. They are not checked again, and many would not pass this check on their own interval, so running
   * this stage on its own output stretches or rejects them. Writing also keeps the program within the position limits
   * of the joints that are not continuous: a waypoint beyond them fails, and a segment whose trajectory leaves them is
   * stretched like any other failure, so that the written program's Ruckig trajectory stays within them, up to Ruckig's
   * position precision. With upsample_dt set, a segment longer than Ruckig's limit of 7600 s fails, though the same
   * program passes without it, and so does an upsample_dt too fine for the sample times to increase. When it returns
   * false, the cause is logged and the program is unchanged.
   * @return True if successful, otherwise false
   */
  bool compute(tesseract::command_language::CompositeInstruction& composite_instruction,
               const tesseract::environment::Environment& env,
               const tesseract::common::ProfileDictionary& profiles) const override;
};
}  // namespace tesseract::time_parameterization

#endif  // TESSERACT_TIME_PARAMETERIZATION_RUCKIG_TRAJECTORY_SMOOTHING_H
