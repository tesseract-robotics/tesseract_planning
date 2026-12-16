/**
 * @file trajopt_ifopt_default_solver_profile.h
 * @brief The solver profile TrajOpt Ifopt uses by default: PIQP when trajopt_sqp was built with it, else OSQP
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
#ifndef TESSERACT_MOTION_PLANNERS_TRAJOPT_IFOPT_DEFAULT_SOLVER_PROFILE_H
#define TESSERACT_MOTION_PLANNERS_TRAJOPT_IFOPT_DEFAULT_SOLVER_PROFILE_H

#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_profile.h>

namespace tesseract::motion_planners
{
/**
 * @brief Create the solver profile TrajOptIfoptMotionPlanner uses when a request has none, at its default settings
 * @details A TrajOptIfoptPIQPSolverProfile when trajopt_sqp was built with PIQP, else a TrajOptIfoptOSQPSolverProfile.
 * The choice is compiled into this library, so every caller gets the same solver as the planner.
 */
TrajOptIfoptSolverProfile::Ptr createTrajOptIfoptDefaultSolverProfile();
}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_TRAJOPT_IFOPT_DEFAULT_SOLVER_PROFILE_H
