/**
 * @file joint_state_outside_limits_error.h
 * @brief Errors raised by the simple planner for joint states outside the joint limits
 *
 * @author Jelle Feringa
 * @date December 9, 2026
 *
 * @copyright Copyright (c) 2026, Southwest Research Institute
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
#ifndef TESSERACT_MOTION_PLANNERS_SIMPLE_JOINT_STATE_OUTSIDE_LIMITS_ERROR_H
#define TESSERACT_MOTION_PLANNERS_SIMPLE_JOINT_STATE_OUTSIDE_LIMITS_ERROR_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <stdexcept>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract::motion_planners
{
/** @brief One joint of a joint state that lies outside its limits */
struct JointLimitViolation
{
  std::string joint_name;
  double value{ 0 };
  double lower_limit{ 0 };
  double upper_limit{ 0 };
};

/**
 * @brief A joint state given to the planner lies outside the joint limits
 * @details This is invalid input: the planner does not repair it. Moving it into the limits is an explicit,
 * bounded choice made before planning (e.g. FixStateBoundsTask).
 */
class JointStateOutsideLimitsError : public std::runtime_error
{
public:
  /**
   * @param state_description Which state is outside the limits, e.g. "Start state (move instruction 0)"
   * @param violations The joints outside their limits, at least one
   */
  JointStateOutsideLimitsError(const std::string& state_description, std::vector<JointLimitViolation> violations);
  ~JointStateOutsideLimitsError() override;
  JointStateOutsideLimitsError(const JointStateOutsideLimitsError&) = default;
  JointStateOutsideLimitsError& operator=(const JointStateOutsideLimitsError&) = default;
  JointStateOutsideLimitsError(JointStateOutsideLimitsError&&) = default;
  JointStateOutsideLimitsError& operator=(JointStateOutsideLimitsError&&) = default;

  /** @brief The joints outside their limits */
  const std::vector<JointLimitViolation>& getViolations() const;

private:
  std::vector<JointLimitViolation> violations_;
};

/**
 * @brief A joint state produced by the planner lies further outside the joint limits than numerical residue explains
 * @details The input states are checked against the limits before planning, so this indicates a defect in the
 * interpolation, not invalid input.
 */
class PlannedStateOutsideLimitsError : public std::runtime_error
{
public:
  /**
   * @param state_description Which planned state is outside the limits, e.g. "Planned state (move instruction 3)"
   * @param violations The joints outside their limits, at least one
   * @param tolerance The deviation beyond a limit that is accepted as numerical residue
   */
  PlannedStateOutsideLimitsError(const std::string& state_description,
                                 std::vector<JointLimitViolation> violations,
                                 double tolerance);
  ~PlannedStateOutsideLimitsError() override;
  PlannedStateOutsideLimitsError(const PlannedStateOutsideLimitsError&) = default;
  PlannedStateOutsideLimitsError& operator=(const PlannedStateOutsideLimitsError&) = default;
  PlannedStateOutsideLimitsError(PlannedStateOutsideLimitsError&&) = default;
  PlannedStateOutsideLimitsError& operator=(PlannedStateOutsideLimitsError&&) = default;

  /** @brief The joints outside their limits */
  const std::vector<JointLimitViolation>& getViolations() const;

private:
  std::vector<JointLimitViolation> violations_;
};

}  // namespace tesseract::motion_planners
#endif  // TESSERACT_MOTION_PLANNERS_SIMPLE_JOINT_STATE_OUTSIDE_LIMITS_ERROR_H
