/**
 * @file corner_blending_unit.cpp
 * @brief Corner blends stay within their radius of the polyline, are smooth, and reproduce what needs no blend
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
#include <gtest/gtest.h>
#include <Eigen/Core>
#include <random>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/poly/joint_waypoint_poly.h>
#include <tesseract/command_language/utils.h>
#include <tesseract/motion_planners/simple/corner_blending.h>

using tesseract::motion_planners::blendCorners;
using tesseract::motion_planners::BlendedPath;
using tesseract::motion_planners::CornerBlendOptions;
using tesseract::motion_planners::CornerBlendResult;

namespace
{
/** @brief Distance from q to the segment from a to b */
double segmentDistance(const Eigen::VectorXd& q, const Eigen::VectorXd& a, const Eigen::VectorXd& b)
{
  const Eigen::VectorXd ab = b - a;
  const double t = std::clamp((q - a).dot(ab) / ab.squaredNorm(), 0.0, 1.0);
  return (q - (a + t * ab)).norm();
}

/** @brief Distance from q to the polyline through the columns of p */
double polylineDistance(const Eigen::VectorXd& q, const Eigen::MatrixXd& p)
{
  double d = std::numeric_limits<double>::infinity();
  for (Eigen::Index j = 0; j + 1 < p.cols(); ++j)
    d = std::min(d, segmentDistance(q, p.col(j), p.col(j + 1)));
  return d;
}

/** @brief A planar 90 degree corner at (1, 0) between two unit edges */
Eigen::MatrixXd rightAngle()
{
  Eigen::MatrixXd p(2, 3);
  p << 0, 1, 1, 0, 0, 1;
  return p;
}

/** @brief A random walk of n waypoints in a six-dimensional joint space with edges of the given length range */
Eigen::MatrixXd randomPolyline(std::mt19937& rng, Eigen::Index n, double min_edge, double max_edge)
{
  std::normal_distribution<double> normal;
  std::uniform_real_distribution<double> length(min_edge, max_edge);
  Eigen::MatrixXd p(6, n);
  p.col(0).setZero();
  for (Eigen::Index j = 1; j < n; ++j)
  {
    Eigen::VectorXd d(6);
    for (Eigen::Index k = 0; k < 6; ++k)
      d(k) = normal(rng);
    p.col(j) = p.col(j - 1) + length(rng) * d.normalized();
  }
  return p;
}

/** @brief Checks that a result starts and ends at the polyline ends and has at least min_samples samples */
void expectEnds(const CornerBlendResult& result, const Eigen::MatrixXd& p, long min_samples)
{
  ASSERT_GE(result.states.cols(), min_samples);
  EXPECT_TRUE(result.states.col(0).isApprox(p.col(0), 1e-14));
  EXPECT_TRUE(result.states.col(result.states.cols() - 1).isApprox(p.col(p.cols() - 1), 1e-14));
  EXPECT_EQ(result.waypoint_indices.front(), 0);
  EXPECT_EQ(result.waypoint_indices.back(), result.states.cols() - 1);
}
}  // namespace

/** A straight path is unchanged: every sample lies on the line, in order, whatever the radii */
TEST(TesseractMotionPlannersSimpleCornerBlendingUnit, StraightPathIsUnchanged)  // NOLINT
{
  Eigen::MatrixXd p(3, 4);
  p << 0, 0.5, 1, 2, 0, 0.5, 1, 2, 0, -0.5, -1, -2;
  const Eigen::VectorXd radii = Eigen::VectorXd::Constant(4, 0.2);
  const CornerBlendResult result = blendCorners(p, radii);
  expectEnds(result, p, 25);

  const Eigen::VectorXd direction = (p.col(3) - p.col(0)).normalized();
  double previous = -1;
  for (Eigen::Index i = 0; i < result.states.cols(); ++i)
  {
    const Eigen::VectorXd q = result.states.col(i);
    EXPECT_LT(segmentDistance(q, p.col(0), p.col(3)), 1e-12);
    const double along = q.dot(direction);
    EXPECT_GT(along, previous);
    previous = along;
  }
}

/** Radius zero reproduces the polyline, and each waypoint is a sample */
TEST(TesseractMotionPlannersSimpleCornerBlendingUnit, RadiusZeroReproducesPolyline)  // NOLINT
{
  std::mt19937 rng(7);
  const Eigen::MatrixXd p = randomPolyline(rng, 7, 0.1, 1.0);
  const CornerBlendResult result = blendCorners(p, Eigen::VectorXd::Zero(7));
  expectEnds(result, p, 25);

  for (Eigen::Index i = 0; i < result.states.cols(); ++i)
  {
    EXPECT_LT(polylineDistance(result.states.col(i), p), 1e-12);
  }
  for (Eigen::Index j = 0; j < p.cols(); ++j)
  {
    const Eigen::VectorXd q = result.states.col(result.waypoint_indices[static_cast<std::size_t>(j)]);
    EXPECT_TRUE(q.isApprox(p.col(j), 1e-14)) << "waypoint " << j;
  }
  // Each edge is sampled in order along its own segment
  for (Eigen::Index j = 0; j + 1 < p.cols(); ++j)
  {
    for (Eigen::Index i = result.waypoint_indices[static_cast<std::size_t>(j)];
         i <= result.waypoint_indices[static_cast<std::size_t>(j + 1)];
         ++i)
      EXPECT_LT(segmentDistance(result.states.col(i), p.col(j), p.col(j + 1)), 1e-12);
  }
}

/**
 * A 90 degree corner at several radii, evaluated densely in the curve parameter: the curve leaves the polyline only
 * within the radius of the corner, by at most the radius; the blend has the same shape at every radius, so its largest
 * deviation is a fixed fraction of the radius; and by symmetry the middle of the blend lies on the bisector x + y = 1
 */
TEST(TesseractMotionPlannersSimpleCornerBlendingUnit, RightAngleAtSeveralRadii)  // NOLINT
{
  const Eigen::MatrixXd p = rightAngle();
  const Eigen::Vector2d corner(1, 0);
  double ratio{ -1 };
  for (const double r : { 1e-5, 0.01, 0.05, 0.1, 0.25, 0.5 })
  {
    const BlendedPath path(p, Eigen::Vector3d(0, r, 0));
    EXPECT_DOUBLE_EQ(path.radii()(1), r);

    double max_deviation = 0;
    constexpr int n = 20000;
    for (int i = 0; i <= n; ++i)
    {
      const Eigen::VectorXd q = path.position(path.length() * i / n);
      const double deviation = polylineDistance(q, p);
      max_deviation = std::max(max_deviation, deviation);
      EXPECT_LE(deviation, r * (1 + 1e-12)) << "r " << r;
      if ((q - corner).norm() > r * (1 + 1e-12))
      {
        EXPECT_LT(deviation, 1e-12) << "r " << r << ", parameter " << i;
      }
    }
    if (ratio < 0)
      ratio = max_deviation / r;
    EXPECT_GT(ratio, 0.1);
    EXPECT_NEAR(max_deviation / r, ratio, 1e-3 * ratio) << "r " << r;

    const Eigen::VectorXd middle = path.position(path.waypointParameters()(1));
    EXPECT_NEAR(middle(0) + middle(1), 1.0, 1e-12) << "r " << r;
    EXPECT_NEAR(polylineDistance(middle, p), max_deviation, 1e-3 * r) << "r " << r;

    const CornerBlendResult result = blendCorners(p, Eigen::Vector3d(0, r, 0));
    expectEnds(result, p, 25);
    EXPECT_TRUE(result.states.col(result.waypoint_indices[1]).isApprox(middle, 1e-14));
  }
}

/** A radius larger than half an adjacent edge is clamped to it */
TEST(TesseractMotionPlannersSimpleCornerBlendingUnit, RadiusIsClampedToHalfTheEdge)  // NOLINT
{
  const Eigen::MatrixXd p = rightAngle();
  const CornerBlendResult result = blendCorners(p, Eigen::Vector3d(3, 2, 3));
  EXPECT_DOUBLE_EQ(result.radii(0), 0);
  EXPECT_DOUBLE_EQ(result.radii(1), 0.5);
  EXPECT_DOUBLE_EQ(result.radii(2), 0);
  for (Eigen::Index i = 0; i < result.states.cols(); ++i)
  {
    EXPECT_LE(polylineDistance(result.states.col(i), p), 0.5 + 1e-12);
  }
}

/**
 * Random joint-space polylines, long and short edges, random radii: every sample of edge j deviates from the
 * polyline by at most the larger radius of the two corners of that edge; samples are no farther apart than max_step
 */
TEST(TesseractMotionPlannersSimpleCornerBlendingUnit, DeviationIsBoundedByTheRadius)  // NOLINT
{
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  for (int trial = 0; trial < 40; ++trial)
  {
    const bool short_edges = trial % 2 == 1;
    const Eigen::Index n = 3 + trial % 9;
    const Eigen::MatrixXd p = randomPolyline(rng, n, short_edges ? 0.05 : 0.3, short_edges ? 0.4 : 1.5);
    Eigen::VectorXd radii(n);
    for (Eigen::Index j = 0; j < n; ++j)
      radii(j) = (unit(rng) < 0.2) ? 0.0 : 0.3 * unit(rng);

    CornerBlendOptions options;
    options.max_step = 0.02;
    const CornerBlendResult result = blendCorners(p, radii, options);
    expectEnds(result, p, options.min_samples);

    for (Eigen::Index j = 0; j + 1 < n; ++j)
    {
      const double bound = std::max(result.radii(j), result.radii(j + 1));
      for (Eigen::Index i = result.waypoint_indices[static_cast<std::size_t>(j)];
           i <= result.waypoint_indices[static_cast<std::size_t>(j + 1)];
           ++i)
        EXPECT_LE(polylineDistance(result.states.col(i), p), bound + 1e-12) << "trial " << trial << ", edge " << j;
    }
    for (Eigen::Index i = 1; i < result.states.cols(); ++i)
    {
      EXPECT_LE((result.states.col(i) - result.states.col(i - 1)).norm(), options.max_step * 1.01) << "trial " << trial;
    }
  }
}

/** Between blends the curve follows the polyline exactly: away from every corner ball the deviation is zero */
TEST(TesseractMotionPlannersSimpleCornerBlendingUnit, SpansBetweenBlendsAreStraight)  // NOLINT
{
  std::mt19937 rng(3);
  const Eigen::MatrixXd p = randomPolyline(rng, 8, 0.6, 1.2);
  const Eigen::VectorXd radii = Eigen::VectorXd::Constant(8, 0.2);
  const CornerBlendResult result = blendCorners(p, radii);

  Eigen::Index straight{ 0 };
  for (Eigen::Index i = 0; i < result.states.cols(); ++i)
  {
    const Eigen::VectorXd q = result.states.col(i);
    const double to_corner = (p.middleCols(1, p.cols() - 2).colwise() - q).colwise().norm().minCoeff();
    if (to_corner > 0.2 * (1 + 1e-12))
    {
      EXPECT_LT(polylineDistance(q, p), 1e-12) << "sample " << i;
      ++straight;
    }
  }
  EXPECT_GT(straight, result.states.cols() / 2);
}

/**
 * Two corners closer than min_corner_spacing are turned in one motion, with no straight span between them; further
 * apart they are separated by a straight span. Either way the deviation stays within the radius.
 */
TEST(TesseractMotionPlannersSimpleCornerBlendingUnit, CloseCornersHaveNoStraightSpan)  // NOLINT
{
  Eigen::MatrixXd p(2, 4);
  p << 0, 1, 1, 0, 0, 0, 0.2, 0.2;
  const Eigen::Vector4d radii(0, 0.1, 0.1, 0);
  for (const double spacing : { 0.3, 0.1 })
  {
    const BlendedPath path(p, radii, spacing);
    // Points of the curve between the two corners that lie on the short edge
    const double u1 = path.waypointParameters()(1);
    const double u2 = path.waypointParameters()(2);
    int on_edge{ 0 };
    for (int i = 0; i <= 2000; ++i)
    {
      if (polylineDistance(path.position(u1 + (u2 - u1) * i / 2000), p) < 1e-12)
        ++on_edge;
    }
    if (spacing > 0.2)
      EXPECT_LT(on_edge, 20);  // by symmetry it touches the edge at one point, with contact of fourth order
    else
    {
      EXPECT_GT(on_edge, 100);
    }
    constexpr int n = 20000;
    for (int i = 0; i <= n; ++i)
    {
      EXPECT_LE(polylineDistance(path.position(path.length() * i / n), p), 0.1 + 1e-12) << "spacing " << spacing;
    }
  }
}

/**
 * The first three derivatives are continuous (the spline has degree 4 and simple interior knots), and they vanish at
 * both ends so the motion can start and end at rest
 */
TEST(TesseractMotionPlannersSimpleCornerBlendingUnit, ContinuityAndEndConditions)  // NOLINT
{
  std::mt19937 rng(11);
  const Eigen::MatrixXd p = randomPolyline(rng, 6, 0.5, 1.0);
  const BlendedPath path(p, Eigen::VectorXd::Constant(6, 0.2));

  for (int order = 1; order <= 3; ++order)
  {
    EXPECT_LT(path.derivative(0, order).norm(), 1e-9) << "order " << order;
    EXPECT_LT(path.derivative(path.length(), order).norm(), 1e-9) << "order " << order;
  }
  EXPECT_GT(path.derivative(0, 4).norm(), 0);
  EXPECT_GT(path.derivative(path.length() / 2, 1).norm(), 0);

  // Across each interior knot the jump of derivative k over a step h is of order h times derivative k + 1
  const auto& knots = path.knots();
  constexpr double h = 1e-7;
  for (Eigen::Index k = BlendedPath::DEGREE + 1; k < knots.size() - BlendedPath::DEGREE - 1; ++k)
  {
    EXPECT_LT(knots(k), knots(k + 1)) << "interior knots are simple";
    for (int order = 0; order <= 3; ++order)
    {
      const Eigen::VectorXd left = path.derivative(knots(k) - h, order);
      const Eigen::VectorXd right = path.derivative(knots(k) + h, order);
      const double scale =
          path.derivative(knots(k) - h, order + 1).norm() + path.derivative(knots(k) + h, order + 1).norm();
      EXPECT_LE((left - right).norm(), 4 * h * scale + 1e-9) << "knot " << k << ", order " << order;
    }
  }
  EXPECT_THROW(path.derivative(0, -1), std::invalid_argument);  // NOLINT
  EXPECT_EQ(path.derivative(0, 5).norm(), 0);
}

/** Short paths still get the minimum number of samples; a path that does not move is its single point */
TEST(TesseractMotionPlannersSimpleCornerBlendingUnit, MinimumSamplesAndDegenerateInput)  // NOLINT
{
  Eigen::MatrixXd p(2, 2);
  p << 0, 1e-3, 0, 0;
  const CornerBlendResult result = blendCorners(p, Eigen::Vector2d::Zero());
  expectEnds(result, p, 25);

  const Eigen::MatrixXd still = Eigen::MatrixXd::Ones(3, 4);
  const CornerBlendResult point = blendCorners(still, Eigen::VectorXd::Zero(4));
  EXPECT_EQ(point.states.cols(), 1);
  EXPECT_EQ(point.waypoint_indices, (std::vector<Eigen::Index>{ 0, 0, 0, 0 }));

  // Consecutive duplicates map to one sample
  Eigen::MatrixXd dup(2, 4);
  dup << 0, 1, 1, 1, 0, 0, 0, 1;
  const CornerBlendResult merged = blendCorners(dup, Eigen::Vector4d(0, 0.2, 0.3, 0));
  EXPECT_EQ(merged.waypoint_indices[1], merged.waypoint_indices[2]);
  EXPECT_DOUBLE_EQ(merged.radii(1), 0.2);

  EXPECT_THROW(blendCorners(p, Eigen::Vector3d::Zero()), std::invalid_argument);      // NOLINT
  EXPECT_THROW(blendCorners(p, Eigen::Vector2d(0, -1)), std::invalid_argument);       // NOLINT
  EXPECT_THROW(BlendedPath(still, Eigen::VectorXd::Zero(4)), std::invalid_argument);  // NOLINT
}

/** The program overload replaces each move by its edge's samples in place, keeping nesting and metadata */
TEST(TesseractMotionPlannersSimpleCornerBlendingUnit, ProgramIsDensifiedInPlace)  // NOLINT
{
  using tesseract::command_language::CompositeInstruction;
  using tesseract::command_language::JointWaypoint;
  using tesseract::command_language::JointWaypointPoly;
  using tesseract::command_language::MoveInstruction;
  using tesseract::command_language::MoveInstructionPoly;
  using tesseract::command_language::MoveInstructionType;
  using tesseract::command_language::StateWaypoint;

  const std::vector<tesseract::common::JointId> ids{ "j1", "j2" };
  const Eigen::MatrixXd p = rightAngle();

  CompositeInstruction program("DEFAULT");
  program.push_back(MoveInstruction(StateWaypoint(ids, p.col(0)), MoveInstructionType::FREESPACE, "START"));
  CompositeInstruction segment("SEGMENT");
  segment.push_back(MoveInstruction(JointWaypoint(ids, p.col(1)), MoveInstructionType::FREESPACE, "CORNER"));
  segment.push_back(MoveInstruction(JointWaypoint(ids, p.col(2)), MoveInstructionType::FREESPACE, "END"));
  program.push_back(segment);

  const double r = 0.2;
  const CompositeInstruction blended = blendCorners(program, Eigen::Vector3d(0, r, 0));
  const CornerBlendResult reference = blendCorners(p, Eigen::Vector3d(0, r, 0));

  ASSERT_EQ(blended.size(), 2);
  EXPECT_TRUE(blended[0].isMoveInstruction());
  ASSERT_TRUE(blended[1].isCompositeInstruction());
  EXPECT_EQ(blended[1].as<CompositeInstruction>().getProfile(), "SEGMENT");

  const auto moves = blended.flatten(tesseract::command_language::moveFilter);
  ASSERT_EQ(static_cast<Eigen::Index>(moves.size()), reference.states.cols());
  for (std::size_t i = 0; i < moves.size(); ++i)
  {
    const auto& move = moves[i].get().as<MoveInstructionPoly>();
    const Eigen::VectorXd q = tesseract::command_language::getJointPosition(move.getWaypoint());
    EXPECT_TRUE(q.isApprox(reference.states.col(static_cast<Eigen::Index>(i)), 1e-14));
    EXPECT_LE(polylineDistance(q, p), r + 1e-12);
  }
  const auto& corner = moves[static_cast<std::size_t>(reference.waypoint_indices[1])].get().as<MoveInstructionPoly>();
  EXPECT_EQ(corner.getProfile(), "CORNER");
  EXPECT_TRUE(corner.getWaypoint().as<JointWaypointPoly>().isConstrained());
  const auto& child = moves[1].get().as<MoveInstructionPoly>();
  EXPECT_EQ(child.getProfile(), "CORNER");
  EXPECT_FALSE(child.getWaypoint().as<JointWaypointPoly>().isConstrained());
  EXPECT_EQ(moves.back().get().as<MoveInstructionPoly>().getProfile(), "END");
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
