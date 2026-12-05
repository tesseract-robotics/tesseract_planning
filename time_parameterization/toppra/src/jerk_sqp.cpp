/**
 * @file jerk_sqp.cpp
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Sparse>
#include <unsupported/Eigen/Splines>
#include <piqp/piqp.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/toppra/jerk_sqp.h>

namespace tesseract::time_parameterization
{
namespace
{
using SparseMatrix = Eigen::SparseMatrix<double, Eigen::ColMajor, int>;
using Triplets = std::vector<Eigen::Triplet<double, int>>;
using Spline = Eigen::Spline<double, 1>;

constexpr int DEGREE = 3;
constexpr double INF = std::numeric_limits<double>::infinity();

/**
 * @brief x, x' and x'' at one position as linear functions of the decision variables
 * @details A cubic B-spline has at most four nonzero basis functions at a position, a finite-difference stencil
 * three points.
 */
struct Site
{
  std::array<Eigen::Index, DEGREE + 1> index{};
  /** @brief The coefficients of x, x' and x'' on the variables of index */
  std::array<std::array<double, DEGREE + 1>, 3> coefficients{};
  std::size_t count{ 0 };

  /** @brief coefficient x + slope x' + curvature x'' as a row of a matrix */
  void append(Triplets& triplets, int row, const std::array<double, 3>& combination) const
  {
    for (std::size_t i = 0; i < count; ++i)
    {
      double value = 0;
      for (std::size_t order = 0; order < 3; ++order)
        value += combination.at(order) * coefficients.at(order).at(i);
      if (value != 0.0)
        triplets.emplace_back(row, static_cast<int>(index.at(i)), value);
    }
  }

  /** @brief x or one of its derivatives for the given variables */
  double evaluate(const Eigen::VectorXd& variables, std::size_t order) const
  {
    double value = 0;
    for (std::size_t i = 0; i < count; ++i)
      value += coefficients.at(order).at(i) * variables[index.at(i)];
    return value;
  }
};

/** @brief The clamped knot vector of a cubic B-spline with the grid points as its knots */
Eigen::VectorXd knotVector(const Eigen::VectorXd& grid)
{
  const Eigen::Index n = grid.size();
  Eigen::VectorXd knots(n + (2 * static_cast<Eigen::Index>(DEGREE)));
  knots.head(DEGREE).setConstant(grid[0]);
  knots.segment(DEGREE, n) = grid;
  knots.tail(DEGREE).setConstant(grid[n - 1]);
  return knots;
}

/** @brief The derivatives at a position of the Lagrange polynomials through three nodes */
void lagrangeDerivatives(const std::array<double, 3>& nodes,
                         double at,
                         std::array<double, 3>& first,
                         std::array<double, 3>& second)
{
  for (std::size_t i = 0; i < 3; ++i)
  {
    const std::size_t a = (i + 1) % 3;
    const std::size_t b = (i + 2) % 3;
    const double denominator = (nodes.at(i) - nodes.at(a)) * (nodes.at(i) - nodes.at(b));
    first.at(i) = ((at - nodes.at(a)) + (at - nodes.at(b))) / denominator;
    second.at(i) = 2.0 / denominator;
  }
}

/** @brief Builds the site of a position for either discretization */
class SiteBuilder
{
public:
  SiteBuilder(const JerkSqpProblem& problem) : problem_(problem)
  {
    if (problem.discretization == JerkSqpDiscretization::CUBIC_B_SPLINE)
      knots_ = knotVector(problem.grid).transpose().array();
  }

  Eigen::Index numVariables() const
  {
    const Eigen::Index n = problem_.grid.size();
    return problem_.discretization == JerkSqpDiscretization::CUBIC_B_SPLINE ? n + DEGREE - 1 : n;
  }

  std::optional<Site> operator()(double position) const
  {
    const Eigen::VectorXd& grid = problem_.grid;
    const Eigen::Index n = grid.size();
    if (!(position >= grid[0] - 1e-12) || !(position <= grid[n - 1] + 1e-12))
      return std::nullopt;
    position = std::clamp(position, grid[0], grid[n - 1]);

    Site site;
    if (problem_.discretization == JerkSqpDiscretization::CUBIC_B_SPLINE)
    {
      const Eigen::Index span = Spline::Span(position, DEGREE, knots_);
      const auto basis = Spline::BasisFunctionDerivatives(position, 2, DEGREE, knots_);
      site.count = DEGREE + 1;
      for (std::size_t b = 0; b < site.count; ++b)
      {
        site.index.at(b) = span - DEGREE + static_cast<Eigen::Index>(b);
        for (std::size_t order = 0; order < 3; ++order)
          site.coefficients.at(order).at(b) = basis(static_cast<Eigen::Index>(order), static_cast<Eigen::Index>(b));
      }
      return site;
    }

    // Finite differences: the position must be a grid point
    const auto* found = std::lower_bound(grid.data(), grid.data() + n, position - 1e-12);
    const auto k = static_cast<Eigen::Index>(found - grid.data());
    if (k >= n || std::abs(grid[k] - position) > 1e-12 * (1.0 + std::abs(position)) || n < 3)
      return std::nullopt;

    const Eigen::Index first = std::clamp<Eigen::Index>(k - 1, 0, n - 3);
    std::array<double, 3> nodes{ grid[first], grid[first + 1], grid[first + 2] };
    std::array<double, 3> d1{};
    std::array<double, 3> d2{};
    lagrangeDerivatives(nodes, grid[k], d1, d2);
    site.count = 3;
    for (std::size_t i = 0; i < 3; ++i)
    {
      site.index.at(i) = first + static_cast<Eigen::Index>(i);
      site.coefficients[0].at(i) = (first + static_cast<Eigen::Index>(i) == k) ? 1.0 : 0.0;
      site.coefficients[1].at(i) = d1.at(i);
      site.coefficients[2].at(i) = d2.at(i);
    }
    return site;
  }

  const Spline::KnotVectorType& knots() const { return knots_; }

private:
  const JerkSqpProblem& problem_;
  Spline::KnotVectorType knots_;
};

/** @brief The weights of the trapezoidal rule on the grid */
Eigen::VectorXd trapezoidWeights(const Eigen::VectorXd& grid)
{
  const Eigen::Index n = grid.size();
  Eigen::VectorXd weights = Eigen::VectorXd::Zero(n);
  for (Eigen::Index k = 0; k + 1 < n; ++k)
  {
    const double half = 0.5 * (grid[k + 1] - grid[k]);
    weights[k] += half;
    weights[k + 1] += half;
  }
  return weights;
}
}  // namespace

double JerkSqpResult::evaluate(double s, int order) const
{
  if (control_points.size() == 0 || order < 0 || order > 2)
    return std::numeric_limits<double>::quiet_NaN();

  if (discretization == JerkSqpDiscretization::FINITE_DIFFERENCES)
  {
    JerkSqpProblem problem;
    problem.discretization = discretization;
    problem.grid = knots;
    const std::optional<Site> site = SiteBuilder(problem)(s);
    return site ? site->evaluate(control_points, static_cast<std::size_t>(order)) :
                  std::numeric_limits<double>::quiet_NaN();
  }

  const Spline spline(knots.transpose().array(), control_points.transpose());
  const double clamped = std::clamp(s, knots[0], knots[knots.size() - 1]);
  if (order == 0)
    return spline(clamped)(0);
  return spline.derivatives(clamped, order)(0, order);
}

JerkSqpResult solveJerkSqp(const JerkSqpProblem& problem, const Eigen::VectorXd& start, const JerkSqpSettings& settings)
{
  JerkSqpResult result;
  result.discretization = problem.discretization;
  const Eigen::Index n = problem.grid.size();
  if (n < 3 || start.size() != n || problem.upper.size() != n)
  {
    result.message = "the grid, the start and the upper bounds must have the same size, at least three";
    return result;
  }

  const double min_value = problem.min_value;
  const SiteBuilder site_at(problem);
  const Eigen::Index num_variables = site_at.numVariables();
  const Eigen::VectorXd weights = trapezoidWeights(problem.grid);
  if (problem.discretization == JerkSqpDiscretization::CUBIC_B_SPLINE)
    result.knots = site_at.knots().transpose().matrix();
  else
    result.knots = problem.grid;

  // The sites of the grid points, and the matrix that takes the variables to x there
  std::vector<Site> grid_sites;
  Triplets value_triplets;
  for (Eigen::Index k = 0; k < n; ++k)
  {
    const std::optional<Site> site = site_at(problem.grid[k]);
    if (!site)
    {
      result.message = "a grid point lies off the spline: " + std::to_string(problem.grid[k]);
      return result;
    }
    grid_sites.push_back(*site);
    grid_sites.back().append(value_triplets, static_cast<int>(k), { 1.0, 0.0, 0.0 });
  }
  SparseMatrix values(static_cast<int>(n), static_cast<int>(num_variables));
  values.setFromTriplets(value_triplets.begin(), value_triplets.end());

  auto duration = [&](const Eigen::VectorXd& variables) {
    return weights.dot((values * variables).cwiseMax(min_value).cwiseInverse().cwiseSqrt());
  };

  // The equality constraints: x at both ends, and x' there where given
  Triplets equality;
  std::vector<double> equality_values;
  auto add_equality = [&](const Site& site, const std::array<double, 3>& combination, double value) {
    site.append(equality, static_cast<int>(equality_values.size()), combination);
    equality_values.push_back(value);
  };
  add_equality(grid_sites.front(), { 1.0, 0.0, 0.0 }, min_value);
  add_equality(grid_sites.back(), { 1.0, 0.0, 0.0 }, min_value);
  if (std::isfinite(problem.start_slope))
    add_equality(grid_sites.front(), { 0.0, 1.0, 0.0 }, problem.start_slope);
  if (std::isfinite(problem.end_slope))
    add_equality(grid_sites.back(), { 0.0, 1.0, 0.0 }, problem.end_slope);
  SparseMatrix equality_matrix(static_cast<int>(equality_values.size()), static_cast<int>(num_variables));
  equality_matrix.setFromTriplets(equality.begin(), equality.end());
  const Eigen::VectorXd equality_rhs =
      Eigen::Map<const Eigen::VectorXd>(equality_values.data(), static_cast<Eigen::Index>(equality_values.size()));

  // The fixed inequality rows: the bounds on x at the grid points, then the linear limits
  Triplets fixed;
  std::vector<double> fixed_lower;
  std::vector<double> fixed_upper;
  for (Eigen::Index k = 0; k < n; ++k)
  {
    grid_sites[static_cast<std::size_t>(k)].append(fixed, static_cast<int>(fixed_lower.size()), { 1.0, 0.0, 0.0 });
    fixed_lower.push_back(min_value);
    fixed_upper.push_back(std::max(problem.upper[k], min_value));
  }
  for (const JerkSqpLinearRow& row : problem.linear)
  {
    const std::optional<Site> site = site_at(row.position);
    if (!site)
    {
      result.message = "a linear row lies off the grid: " + std::to_string(row.position);
      return result;
    }
    site->append(fixed, static_cast<int>(fixed_lower.size()), { row.value, row.slope, row.curvature });
    fixed_lower.push_back(row.lower);
    fixed_upper.push_back(row.upper);
  }
  const auto num_fixed = static_cast<int>(fixed_lower.size());
  const auto num_rows = num_fixed + static_cast<int>(problem.jerk.size());

  std::vector<Site> jerk_sites;
  jerk_sites.reserve(problem.jerk.size());
  for (const JerkSqpJerkRow& row : problem.jerk)
  {
    const std::optional<Site> site = site_at(row.position);
    if (!site || !(row.limit > 0.0))
    {
      result.message = "a jerk row lies off the grid or has no positive limit: " + std::to_string(row.position);
      return result;
    }
    jerk_sites.push_back(*site);
  }

  Eigen::VectorXd lower(num_rows);
  Eigen::VectorXd upper(num_rows);
  lower.head(num_fixed) = Eigen::Map<const Eigen::VectorXd>(fixed_lower.data(), num_fixed);
  upper.head(num_fixed) = Eigen::Map<const Eigen::VectorXd>(fixed_upper.data(), num_fixed);
  lower.tail(num_rows - num_fixed).setConstant(-INF);

  // The start as variables. A B-spline interpolates the values, with zero slope at both ends.
  Eigen::VectorXd variables(num_variables);
  if (problem.discretization == JerkSqpDiscretization::FINITE_DIFFERENCES)
  {
    variables = start.cwiseMax(min_value);
  }
  else
  {
    Triplets interpolation = value_triplets;
    Eigen::VectorXd rhs(num_variables);
    rhs.head(n) = start.cwiseMax(min_value);
    rhs.tail(num_variables - n).setZero();
    grid_sites.front().append(interpolation, static_cast<int>(n), { 0.0, 1.0, 0.0 });
    grid_sites.back().append(interpolation, static_cast<int>(n) + 1, { 0.0, 1.0, 0.0 });
    SparseMatrix matrix(static_cast<int>(num_variables), static_cast<int>(num_variables));
    matrix.setFromTriplets(interpolation.begin(), interpolation.end());
    Eigen::SparseLU<SparseMatrix> lu(matrix);
    if (lu.info() != Eigen::Success)
    {
      result.message = "the start cannot be interpolated";
      return result;
    }
    variables = lu.solve(rhs);
  }

  double current = duration(variables);
  result.history.push_back(current);
  for (int round = 1; round <= settings.max_rounds; ++round)
  {
    result.rounds = round;
    const Eigen::VectorXd reference = (values * variables).cwiseMax(min_value);

    // The second-order model of the duration in x at the grid points, taken to the variables. A B-spline has two
    // more variables than grid points; a small proximal term keeps the programme strictly convex in them.
    const Eigen::VectorXd gradient = -0.5 * weights.cwiseProduct(reference.array().pow(-1.5).matrix());
    const Eigen::VectorXd curvature = 0.75 * weights.cwiseProduct(reference.array().pow(-2.5).matrix());
    const double proximal =
        problem.discretization == JerkSqpDiscretization::CUBIC_B_SPLINE ? 1e-10 * curvature.maxCoeff() : 0.0;
    SparseMatrix hessian = SparseMatrix(values.transpose() * curvature.asDiagonal() * values);
    if (proximal > 0.0)
    {
      SparseMatrix identity(static_cast<int>(num_variables), static_cast<int>(num_variables));
      identity.setIdentity();
      hessian += proximal * identity;
    }
    const Eigen::VectorXd linear =
        (values.transpose() * (gradient - curvature.cwiseProduct(reference))) - (proximal * variables);

    // The jerk rows, tangent-linearised at the reference: e + (j/2) xr^(-3/2) x <= (3/2) j xr^(-1/2)
    Triplets rows = fixed;
    for (std::size_t r = 0; r < problem.jerk.size(); ++r)
    {
      const JerkSqpJerkRow& row = problem.jerk[r];
      const Site& site = jerk_sites[r];
      const double xr = std::max(site.evaluate(variables, 0), min_value);
      const int row_index = num_fixed + static_cast<int>(r);
      site.append(rows, row_index, { row.value + (0.5 * row.limit * std::pow(xr, -1.5)), row.slope, row.curvature });
      upper[row_index] = 1.5 * row.limit / std::sqrt(xr);
    }
    SparseMatrix inequality(num_rows, static_cast<int>(num_variables));
    inequality.setFromTriplets(rows.begin(), rows.end());

    piqp::SparseSolver<double> solver;
    solver.settings().eps_abs = settings.eps_abs;
    solver.settings().eps_rel = settings.eps_rel;
    solver.settings().max_iter = settings.max_solver_iterations;
    solver.settings().preconditioner_scale_cost = true;
    solver.setup(hessian, linear, equality_matrix, equality_rhs, inequality, lower, upper);
    // Near min_value the programme is badly scaled, and the dual residual can stall above the tolerance while the
    // iterate is feasible to it. Such an iterate is used: the line search below only accepts it where it pays.
    const piqp::Status status = solver.solve();
    result.solver_iterations += static_cast<int>(solver.result().info.iter);
    const bool usable = status == piqp::Status::PIQP_MAX_ITER_REACHED &&
                        solver.result().info.primal_res <= settings.eps_abs &&
                        solver.result().info.dual_res <= 1e3 * settings.eps_abs;
    if (status != piqp::Status::PIQP_SOLVED && !usable)
    {
      result.message = std::string("PIQP: ") + piqp::status_to_string(status) + " in round " + std::to_string(round) +
                       " after " + std::to_string(solver.result().info.iter) + " iterations, primal residual " +
                       std::to_string(solver.result().info.primal_res) + ", dual residual " +
                       std::to_string(solver.result().info.dual_res);
      // The current iterate is feasible once a round has been taken from a feasible start: keep it
      if (round > 1 || settings.start_is_feasible)
        break;
      result.control_points = variables;
      return result;
    }

    // Backtracking on the true duration. Every point on the segment is feasible once the reference is.
    const Eigen::VectorXd step = solver.result().x - variables;
    double t = 1.0;
    if (settings.start_is_feasible || round > 1)
    {
      const double decrease = gradient.dot(values * step);
      while (duration(variables + (t * step)) > current + (1e-4 * t * decrease) && t > 1e-6)
        t *= 0.5;
    }
    variables += t * step;
    const double next = duration(variables);
    const double change = std::abs(current - next) / current;
    current = next;
    result.history.push_back(current);
    if (change < settings.tolerance)
      break;
  }

  result.success = true;
  result.control_points = variables;
  result.values = values * variables;
  result.duration = current;
  return result;
}

}  // namespace tesseract::time_parameterization
