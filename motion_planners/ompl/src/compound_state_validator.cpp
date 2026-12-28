/**
 * @file compound_state_validator.cpp
 * @brief Tesseract OMPL planner OMPL compound state validator
 *
 * @author Levi Armstrong
 * @date February 17, 2020
 *
 * @copyright Copyright (c) 2020, Southwest Research Institute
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
#include <ompl/base/SpaceInformation.h>
#include <algorithm>
#include <functional>
#include <iterator>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/ompl/compound_state_validator.h>

namespace tesseract::motion_planners
{
CompoundStateValidator::CompoundStateValidator() : StateValidityChecker(nullptr) {}

CompoundStateValidator::CompoundStateValidator(ompl::base::StateValidityCheckerPtr validator)
  : StateValidityChecker(nullptr)
{
  addStateValidator(std::move(validator));
}

CompoundStateValidator::CompoundStateValidator(ompl::base::StateValidityCheckerFn validator)
  : StateValidityChecker(nullptr)
{
  addStateValidator(std::move(validator));
}

bool CompoundStateValidator::isValid(const ompl::base::State* state) const
{
  for (const auto& fn : validators_)
    if (!fn(state))
      return false;

  return true;
}

double CompoundStateValidator::clearance(const ompl::base::State* state) const
{
  if (clearance_validators_.empty())
    return StateValidityChecker::clearance(state);

  double distance = clearance_validators_.front()->clearance(state);
  for (auto it = std::next(clearance_validators_.begin()); it != clearance_validators_.end(); ++it)
    distance = std::min(distance, (*it)->clearance(state));

  return distance;
}

void CompoundStateValidator::addStateValidator(ompl::base::StateValidityCheckerPtr validator)
{
  using Specs = ompl::base::StateValidityCheckerSpecs;
  const Specs::ClearanceComputationType child_type = validator->getSpecs().clearanceComputationType;
  if (child_type != Specs::NONE)
  {
    Specs::ClearanceComputationType& type = specs_.clearanceComputationType;
    if (clearance_validators_.empty())
      type = child_type;
    else if (type == Specs::APPROXIMATE || child_type == Specs::APPROXIMATE)
      type = Specs::APPROXIMATE;
    else if (type == Specs::BOUNDED_APPROXIMATE || child_type == Specs::BOUNDED_APPROXIMATE)
      type = Specs::BOUNDED_APPROXIMATE;
    else
      type = Specs::EXACT;

    clearance_validators_.push_back(validator);
  }

  auto fn = [validator](const ompl::base::State* state) { return validator->isValid(state); };

  cache_.push_back(std::move(validator));
  validators_.emplace_back(fn);
}

void CompoundStateValidator::addStateValidator(ompl::base::StateValidityCheckerFn validator)
{
  validators_.push_back(std::move(validator));
}

}  // namespace tesseract::motion_planners
