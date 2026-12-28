/**
 * @file compound_state_validator.h
 * @brief Tesseract OMPL planner OMPL compund state validator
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
#ifndef TESSERACT_MOTION_PLANNERS_COMPOUND_STATE_VALIDATOR_H
#define TESSERACT_MOTION_PLANNERS_COMPOUND_STATE_VALIDATOR_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <ompl/base/StateValidityChecker.h>
#include <ompl/base/SpaceInformation.h>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract::motion_planners
{
/**
 * @brief Create a single state validity checker from multiple
 *
 * @par Clearance
 * clearance() is the minimum of clearance() over the child validators that compute it, i.e. whose specs declare a
 * clearanceComputationType other than NONE (for example a StateCollisionValidator built with clearance_distance > 0).
 * Children whose specs say NONE (OMPL's default, whose clearance() is the base value 0) and children added as
 * functions are not consulted, so they do not pull the minimum down to 0. With no child that computes clearance (no
 * children at all, only NONE children, or only functions) clearance() is OMPL's base
 * StateValidityChecker::clearance() and the specs stay NONE.
 *
 * The compound's clearanceComputationType follows its computing children: EXACT if all are EXACT, APPROXIMATE if any
 * is APPROXIMATE, otherwise BOUNDED_APPROXIMATE (the minimum of lower bounds is a lower bound). A child's specs are
 * read when it is added.
 */
class CompoundStateValidator : public ompl::base::StateValidityChecker
{
public:
  CompoundStateValidator();
  CompoundStateValidator(ompl::base::StateValidityCheckerPtr validator);
  CompoundStateValidator(ompl::base::StateValidityCheckerFn validator);

  bool isValid(const ompl::base::State* state) const override;

  /** @brief The minimum clearance over the children that compute it; see the class description */
  double clearance(const ompl::base::State* state) const override;

  void addStateValidator(ompl::base::StateValidityCheckerPtr validator);
  void addStateValidator(ompl::base::StateValidityCheckerFn validator);

private:
  std::vector<ompl::base::StateValidityCheckerPtr> cache_;
  std::vector<ompl::base::StateValidityCheckerFn> validators_;

  /** @brief The children whose specs declare a clearance computation, in the order added */
  std::vector<ompl::base::StateValidityCheckerPtr> clearance_validators_;
};
}  // namespace tesseract::motion_planners
#endif  // TESSERACT_MOTION_PLANNERS_COMPOUND_STATE_VALIDATOR_H
