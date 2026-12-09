/**
 * @file joint_state_outside_limits_error.cpp
 * @brief Errors raised by the simple planner for joint states that do not fit the manipulator's joint limits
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <sstream>
#include <utility>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/simple/joint_state_outside_limits_error.h>

namespace tesseract::motion_planners
{
namespace
{
std::string describe(const std::string& state_description, const std::vector<JointLimitViolation>& violations)
{
  std::ostringstream msg;
  msg << state_description << " is outside joint limits:";
  for (const JointLimitViolation& v : violations)
    msg << " " << v.joint_name << " = " << v.value << " not in [" << v.lower_limit << ", " << v.upper_limit << "]";
  return msg.str();
}
}  // namespace

JointStateOutsideLimitsError::JointStateOutsideLimitsError(const std::string& state_description,
                                                           std::vector<JointLimitViolation> violations)
  : std::runtime_error(describe(state_description, violations)), violations_(std::move(violations))
{
}

JointStateOutsideLimitsError::~JointStateOutsideLimitsError() = default;

const std::vector<JointLimitViolation>& JointStateOutsideLimitsError::getViolations() const { return violations_; }

PlannedStateOutsideLimitsError::PlannedStateOutsideLimitsError(const std::string& state_description,
                                                               std::vector<JointLimitViolation> violations)
  : std::runtime_error(describe(state_description, violations)), violations_(std::move(violations))
{
}

PlannedStateOutsideLimitsError::~PlannedStateOutsideLimitsError() = default;

const std::vector<JointLimitViolation>& PlannedStateOutsideLimitsError::getViolations() const { return violations_; }

JointNotInManipulatorError::JointNotInManipulatorError(std::string joint_name, std::string manipulator_name)
  : std::runtime_error("SimpleMotionPlanner: joint '" + joint_name + "' is not part of manipulator '" +
                       manipulator_name + "'")
  , joint_name_(std::move(joint_name))
  , manipulator_name_(std::move(manipulator_name))
{
}

JointNotInManipulatorError::~JointNotInManipulatorError() = default;

const std::string& JointNotInManipulatorError::getJointName() const { return joint_name_; }

const std::string& JointNotInManipulatorError::getManipulatorName() const { return manipulator_name_; }

}  // namespace tesseract::motion_planners
