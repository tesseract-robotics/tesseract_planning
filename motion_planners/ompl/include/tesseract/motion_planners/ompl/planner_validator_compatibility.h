/**
 * @file planner_validator_compatibility.h
 * @brief Refuse OMPL planners that bypass the motion validator of their SpaceInformation
 *
 * @date November 7, 2026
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
#ifndef TESSERACT_MOTION_PLANNERS_OMPL_PLANNER_VALIDATOR_COMPATIBILITY_H
#define TESSERACT_MOTION_PLANNERS_OMPL_PLANNER_VALIDATOR_COMPATIBILITY_H

#include <stdexcept>

namespace ompl::base
{
class Planner;
}  // namespace ompl::base

namespace tesseract::motion_planners
{
/**
 * @brief A created OMPL planner would bypass the motion validator of its SpaceInformation
 * @details Derives from std::runtime_error, so existing catch sites keep working.
 */
class PlannerValidatorIncompatibleError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/**
 * @brief Throw if the created planner would bypass the motion validator of its SpaceInformation
 * @details EIT* (and EIRM*, which derives from it, EIRMstar.h:70) does not validate edges with the motion
 * validator. In OMPL 1.7 it stores one (EITstar.cpp:57) but never calls it: EITstar::isValid (EITstar.cpp:1272-1279)
 * checks the space's validSegmentCount - 1 interpolated states, each with SpaceInformation::isValid
 * (EITstar.cpp:1362-1365). That equals checkMotion only for a motion validator that does exactly the same, so EIT*
 * is accepted only when the SpaceInformation's motion validator is exactly (not derived from)
 * ompl::base::DiscreteMotionValidator or tesseract::motion_planners::DiscreteMotionValidator. Any other validator,
 * such as ContinuousMotionValidator (CONTINUOUS / LVS_CONTINUOUS collision checking) or one that adds an edge
 * constraint, is refused.
 *
 * Keyed on the planner object that will run, not on a configurator's type or a profile's solver config.
 * @param planner The planner created for this SpaceInformation, before it solves
 * @throws PlannerValidatorIncompatibleError if the planner would bypass the motion validator
 */
void checkPlannerHonoursMotionValidator(const ompl::base::Planner& planner);
}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_OMPL_PLANNER_VALIDATOR_COMPATIBILITY_H
