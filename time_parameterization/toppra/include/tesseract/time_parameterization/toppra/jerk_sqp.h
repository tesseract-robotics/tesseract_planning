/**
 * @file jerk_sqp.h
 * @brief Jerk-limited time-optimal path parameterization as a sequence of convex quadratic programmes
 *
 * @author Jelle Feringa
 * @date December 5, 2026
 *
 * @copyright Copyright (c) 2026, Jelle Feringa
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
#ifndef TESSERACT_TIME_PARAMETERIZATION_TOPPRA_JERK_SQP_H
#define TESSERACT_TIME_PARAMETERIZATION_TOPPRA_JERK_SQP_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
#include <limits>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract::time_parameterization
{
/** @brief How the squared path velocity x(s) and its derivatives are represented */
enum class JerkSqpDiscretization
{
  /**
   * @brief A cubic B-spline with the grid points as its knots: x has two continuous derivatives everywhere, and rows
   * may sit anywhere on the path. The decision variables are its control points.
   */
  CUBIC_B_SPLINE,
  /**
   * @brief x at the grid points, with x' and x'' by three-point finite differences, one-sided at the ends. Rows must
   * sit on grid points. The discretization of the numerical check in the design; kept as a reference.
   */
  FINITE_DIFFERENCES
};

/**
 * @brief A linear limit at one position on the squared path velocity x and its derivatives along the path:
 * lower <= value x + slope x' + curvature x'' <= upper. Either bound may be infinite.
 * @details Joint and tool acceleration limits take this form, with the path acceleration x' / 2.
 */
struct JerkSqpLinearRow
{
  /** @brief The position along the path */
  double position{ 0 };
  double value{ 0 };
  double slope{ 0 };
  double curvature{ 0 };
  double lower{ 0 };
  double upper{ 0 };
};

/**
 * @brief A jerk limit at one position: value x + slope x' + curvature x'' <= limit / sqrt(x), with a positive limit
 * @details The joint jerk is sqrt(x) (q''' x + 3/2 q'' x' + 1/2 q' x''). Its upper limit j is the row
 * (q''', 3/2 q'', 1/2 q', j), its lower limit -j the row (-q''', -3/2 q'', -1/2 q', j).
 */
struct JerkSqpJerkRow
{
  /** @brief The position along the path */
  double position{ 0 };
  double value{ 0 };
  double slope{ 0 };
  double curvature{ 0 };
  double limit{ 0 };
};

/**
 * @brief The fastest squared path velocity x(s) over a grid of path positions, under linear limits and jerk limits,
 * starting and ending at the creep value min_value
 * @details The duration is the trapezoidal rule on x^(-1/2) at the grid points.
 */
struct JerkSqpProblem
{
  JerkSqpDiscretization discretization{ JerkSqpDiscretization::CUBIC_B_SPLINE };

  /** @brief The grid of path positions, strictly increasing, at least two */
  Eigen::VectorXd grid;

  /** @brief The upper bound on x at each grid point, from velocity limits. Infinite where there is none. */
  Eigen::VectorXd upper;

  std::vector<JerkSqpLinearRow> linear;
  std::vector<JerkSqpJerkRow> jerk;

  /**
   * @brief The lower bound on x at the grid points and its value at both ends. x^(-1/2) and its tangent are singular
   * at zero, so the motion starts and ends at the creep path speed sqrt(min_value). Default: 1e-3
   */
  double min_value{ 1e-3 };

  /**
   * @brief x' at the start and at the end, twice the path acceleration there. NaN leaves it free. A motion from rest
   * under a jerk limit reaches the creep speed with a definite acceleration, which these pin.
   */
  double start_slope{ std::numeric_limits<double>::quiet_NaN() };
  double end_slope{ std::numeric_limits<double>::quiet_NaN() };
};

/** @brief Settings of the sequential quadratic programme */
struct JerkSqpSettings
{
  /** @brief The most rounds. Default: 30 */
  int max_rounds{ 30 };

  /** @brief Stop when a round changes the duration by less than this, relative. Default: 1e-5 */
  double tolerance{ 1e-5 };

  /**
   * @brief True if the start is feasible for the true problem, so that every round may take a line search on the
   * duration. Otherwise the first round takes the full step to the minimiser of the first programme, which is
   * feasible. Default: false
   */
  bool start_is_feasible{ false };

  /**
   * @brief Absolute and relative tolerance of the solver of each programme. With x near min_value the programme is
   * badly scaled, and the dual residual stalls near 1e-7 while the primal one is far below; the limits are checked
   * along the motion afterwards in any case. Default: 1e-7, 1e-9
   */
  double eps_abs{ 1e-7 };
  double eps_rel{ 1e-9 };

  /**
   * @brief The most iterations of the solver of each programme. An iterate that is then primal feasible, with a dual
   * residual within a thousand times the tolerance, is used as it is. Default: 250
   */
  int max_solver_iterations{ 250 };
};

/** @brief The squared path velocity found */
struct JerkSqpResult
{
  bool success{ false };
  JerkSqpDiscretization discretization{ JerkSqpDiscretization::CUBIC_B_SPLINE };
  std::string message;
  int rounds{ 0 };

  /** @brief The knot vector and the control points of the B-spline. With finite differences, the grid and x there. */
  Eigen::VectorXd knots;
  Eigen::VectorXd control_points;

  /** @brief x at the grid points */
  Eigen::VectorXd values;

  /** @brief The duration by the trapezoidal rule on x^(-1/2) at the grid points: the objective of the programme */
  double duration{ 0 };

  /** @brief The iterations of the solver, summed over the rounds */
  int solver_iterations{ 0 };

  /** @brief The duration after each round, the start first */
  std::vector<double> history;

  /**
   * @brief x or one of its derivatives along the path at a position: order 0, 1 or 2. With finite differences only at
   * the grid points, NaN elsewhere.
   */
  double evaluate(double s, int order = 0) const;
};

/**
 * @brief Solves the jerk-limited problem as a sequence of convex quadratic programmes
 * @details Each round replaces x^(-1/2) in the jerk limits by its tangent at the current reference, which gives
 * linear limits whose feasible set lies inside the true one (the function is convex and lies above its tangents),
 * and replaces the duration by its second-order model, which has a positive diagonal Hessian in the grid values. The
 * programme is solved with PIQP. A backtracking line search on the true duration follows; every point between a
 * feasible reference and the minimiser is feasible, so every iterate after the first is.
 * @param start x at the grid points to start from. It need not be feasible, and is clamped to min_value.
 */
JerkSqpResult solveJerkSqp(const JerkSqpProblem& problem,
                           const Eigen::VectorXd& start,
                           const JerkSqpSettings& settings);

}  // namespace tesseract::time_parameterization

#endif  // TESSERACT_TIME_PARAMETERIZATION_TOPPRA_JERK_SQP_H
