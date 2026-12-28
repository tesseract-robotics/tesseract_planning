/**
 * @file planner_validator_compatibility.cpp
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

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <ompl/base/DiscreteMotionValidator.h>
#include <ompl/base/Planner.h>
#include <ompl/base/SpaceInformation.h>
#include <ompl/geometric/planners/informedtrees/EITstar.h>
#include <boost/core/demangle.hpp>
#include <typeinfo>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/ompl/discrete_motion_validator.h>
#include <tesseract/motion_planners/ompl/planner_validator_compatibility.h>

namespace tesseract::motion_planners
{
void checkPlannerHonoursMotionValidator(const ompl::base::Planner& planner)
{
  // EIT* and EIRM* validate edges per state with SpaceInformation::isValid and never call the motion validator
  // (OMPL 1.7 EITstar.cpp:57 stores it, EITstar.cpp:1272-1279 and 1362-1365 check edges without it)
  if (dynamic_cast<const ompl::geometric::EITstar*>(&planner) == nullptr)
    return;

  const ompl::base::MotionValidatorPtr& motion_validator = planner.getSpaceInformation()->getMotionValidator();
  if (motion_validator == nullptr)
    throw PlannerValidatorIncompatibleError("Planner " + planner.getName() +
                                            " was created for a SpaceInformation without a motion validator");

  // The two validators whose checkMotion is exactly the per-state check EIT* performs: the states at
  // i / validSegmentCount for i = 1 .. validSegmentCount - 1, plus the end state, each with SpaceInformation::isValid
  const ompl::base::MotionValidator& validator = *motion_validator;
  if (typeid(validator) == typeid(ompl::base::DiscreteMotionValidator) ||
      typeid(validator) == typeid(tesseract::motion_planners::DiscreteMotionValidator))
    return;

  throw PlannerValidatorIncompatibleError("Planner " + planner.getName() +
                                          " validates edges with the state validity checker only and never calls the " +
                                          "motion validator, but this SpaceInformation's motion validator is " +
                                          boost::core::demangle(typeid(validator).name()) +
                                          ". Its checks (continuous collision checking, edge constraints) would be "
                                          "skipped. Use DISCRETE or LVS_DISCRETE "
                                          "collision checking with a discrete motion validator, or another planner.");
}
}  // namespace tesseract::motion_planners
