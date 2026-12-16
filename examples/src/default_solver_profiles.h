/**
 * @file default_solver_profiles.h
 * @brief The solver profiles and QP solver the examples plan with: PIQP when it is built, else OSQP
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
#ifndef TESSERACT_EXAMPLES_DEFAULT_SOLVER_PROFILES_H
#define TESSERACT_EXAMPLES_DEFAULT_SOLVER_PROFILES_H

#include <memory>

#include <tesseract/motion_planners/trajopt/profile/trajopt_profile.h>
#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_profile.h>
#include <trajopt_sqp/qp_solver.h>

#ifdef TRAJOPT_SCO_HAS_PIQP
#include <tesseract/motion_planners/trajopt/profile/trajopt_piqp_solver_profile.h>
#else
#include <tesseract/motion_planners/trajopt/profile/trajopt_osqp_solver_profile.h>
#endif

#ifdef TRAJOPT_SQP_HAS_PIQP
#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_piqp_solver_profile.h>
#include <trajopt_sqp/piqp_solver.h>
#else
#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_osqp_solver_profile.h>
#include <trajopt_sqp/osqp_eigen_solver.h>
#endif

namespace tesseract::examples
{
/** @brief A TrajOpt solver profile at its defaults: PIQP when trajopt_sco was built with it, else OSQP */
inline std::shared_ptr<tesseract::motion_planners::TrajOptSolverProfile> createTrajOptSolverProfile()
{
#ifdef TRAJOPT_SCO_HAS_PIQP
  return std::make_shared<tesseract::motion_planners::TrajOptPIQPSolverProfile>();
#else
  return std::make_shared<tesseract::motion_planners::TrajOptOSQPSolverProfile>();
#endif
}

/** @brief A TrajOpt Ifopt solver profile at its defaults: PIQP when trajopt_sqp was built with it, else OSQP */
inline std::shared_ptr<tesseract::motion_planners::TrajOptIfoptSolverProfile> createTrajOptIfoptSolverProfile()
{
#ifdef TRAJOPT_SQP_HAS_PIQP
  return std::make_shared<tesseract::motion_planners::TrajOptIfoptPIQPSolverProfile>();
#else
  return std::make_shared<tesseract::motion_planners::TrajOptIfoptOSQPSolverProfile>();
#endif
}

/** @brief A trajopt_sqp QP solver at its defaults: PIQP when trajopt_sqp was built with it, else OSQP */
inline trajopt_sqp::QPSolver::Ptr createQPSolver()
{
#ifdef TRAJOPT_SQP_HAS_PIQP
  return std::make_shared<trajopt_sqp::PIQPSolver>();
#else
  return std::make_shared<trajopt_sqp::OSQPEigenSolver>();
#endif
}
}  // namespace tesseract::examples

#endif  // TESSERACT_EXAMPLES_DEFAULT_SOLVER_PROFILES_H
