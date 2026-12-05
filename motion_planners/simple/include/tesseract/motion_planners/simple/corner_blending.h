/**
 * @file corner_blending.h
 * @brief Replaces the corners of a joint-space polyline by blends of bounded deviation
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
#ifndef TESSERACT_MOTION_PLANNERS_SIMPLE_CORNER_BLENDING_H
#define TESSERACT_MOTION_PLANNERS_SIMPLE_CORNER_BLENDING_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/command_language/fwd.h>

namespace tesseract::motion_planners
{
/** @brief Options for sampling a blended path and for placing its control points */
struct CornerBlendOptions
{
  /** @brief Largest joint-space distance (Euclidean norm) between successive samples */
  double max_step{ 0.05 };

  /** @brief Smallest number of samples of a path, however short */
  long min_samples{ 25 };

  /**
   * @brief Corners closer than this joint-space distance get no straight span between their blends
   * @details On such an edge only the inner two extra control points of each corner are placed, so the edge holds no
   * straight span and the two corners are turned in one smooth motion instead of turn, short straight, turn, which
   * oscillates in curvature. It applies only where the adjacent edges are not short too, which the deviation bound
   * needs.
   */
  double min_corner_spacing{ 0.3 };
};

/**
 * @brief A joint-space polyline whose corners are replaced by blends of bounded deviation
 *
 * The path is a clamped B-spline of degree 4, so its third derivative, which jerk limits need, is continuous. Its
 * control polygon is the polyline with every corner of blend radius r > 0 replaced by four extra control points on
 * each of its edges, at distances r / 4, r / 2, 3r / 4 and r from the corner. A corner with r = 0 is repeated degree
 * times, so the curve passes through it. Each end point is repeated degree times, so the first three derivatives
 * vanish at both ends and the motion can start and end at rest. The knots are uniform inside, which gives every blend
 * the same shape at any radius and edge length.
 *
 * Bound. A span of a degree-4 B-spline lies in the convex hull of its 5 control points. A window of 5 consecutive
 * control points either lies on one edge, and then its span is straight and on the polyline, or it straddles one
 * corner and holds only extra points of that corner, all within r of it. So the curve leaves the polyline only inside
 * the ball of radius r around a corner, and follows it exactly in between.
 *
 * On an edge shorter than CornerBlendOptions::min_corner_spacing only the extra points at r / 4 and r / 2 are placed,
 * so the edge holds no straight span. A window straddling one of its corners still lies on two edges, and holds on
 * one side only extra points of that corner; their distance to the edge on the other side is at most r, and distance
 * to a segment is convex, so the span still deviates from the polyline by at most r, although it may reach along the
 * short edge beyond the ball.
 *
 * Radii are clamped to half of each adjacent edge, so the blends of adjacent corners do not overlap. The parameter of
 * the curve runs over [0, length()], the polyline length.
 */
class BlendedPath
{
public:
  /** @brief Degree of the B-spline */
  static constexpr int DEGREE = 4;

  /**
   * @brief Builds the blended path
   * @param waypoints Joint positions, one column per waypoint, at least two distinct ones. Consecutive duplicates are
   * merged.
   * @param radii Blend radius per waypoint, in joint-space distance. Entries for the two end waypoints are ignored.
   * @param min_corner_spacing See CornerBlendOptions::min_corner_spacing
   * @throws std::invalid_argument if the inputs are inconsistent, not finite, a radius is negative, or there are fewer
   * than two distinct waypoints
   */
  BlendedPath(const Eigen::Ref<const Eigen::MatrixXd>& waypoints,
              const Eigen::Ref<const Eigen::VectorXd>& radii,
              double min_corner_spacing = CornerBlendOptions{}.min_corner_spacing);

  /** @brief The joint position at parameter s, clamped to [0, length()] */
  Eigen::VectorXd position(double s) const;

  /**
   * @brief The derivative d^order q / ds^order at parameter s, clamped to [0, length()]
   * @details Orders above the degree are zero.
   * @throws std::invalid_argument if order is negative
   */
  Eigen::VectorXd derivative(double s, int order) const;

  /** @brief The end of the parameter range, equal to the length of the polyline */
  double length() const;

  /** @brief The blend radius per input waypoint after clamping; zero at both ends */
  const Eigen::VectorXd& radii() const;

  /**
   * @brief The parameter of the curve that stands for each input waypoint
   * @details The curve passes through a waypoint of radius zero at that parameter; for a blended corner it is the
   * middle of its blend, between the Greville abscissae of its two innermost extra control points.
   */
  const Eigen::VectorXd& waypointParameters() const;

  /** @brief The control points, one column each */
  const Eigen::MatrixXd& controlPoints() const;

  /** @brief The clamped knot vector over [0, length()] */
  const Eigen::Array<double, 1, Eigen::Dynamic>& knots() const;

  /** @brief The input waypoints after merging consecutive duplicates, one column each */
  const Eigen::MatrixXd& polyline() const;

private:
  Eigen::MatrixXd polyline_;
  Eigen::VectorXd radii_;
  Eigen::VectorXd waypoint_parameters_;
  Eigen::MatrixXd control_points_;
  Eigen::Array<double, 1, Eigen::Dynamic> knots_;
  double length_{ 0 };
};

/** @brief The densified result of blending */
struct CornerBlendResult
{
  /** @brief Samples on the blended curve, one column each, the first and last equal to the end waypoints */
  Eigen::MatrixXd states;

  /** @brief For each input waypoint, the index of the sample that stands for it (see waypointParameters()) */
  std::vector<Eigen::Index> waypoint_indices;

  /** @brief The blend radius per input waypoint after clamping */
  Eigen::VectorXd radii;
};

/**
 * @brief Samples a blended path at roughly uniform arc length
 * @details Each sample lies on the curve. The parameters of the input waypoints are always sampled, so the samples
 * between waypoint_indices[i] and waypoint_indices[i + 1] belong to edge i of the polyline. The step is at most
 * options.max_step (up to the accuracy of an arc length table), and smaller if needed to give options.min_samples.
 */
CornerBlendResult sampleBlendedPath(const BlendedPath& path, const CornerBlendOptions& options = CornerBlendOptions{});

/**
 * @brief Blends the corners of a joint-space polyline and samples the result
 * @param waypoints Joint positions, one column per waypoint
 * @param radii Blend radius per waypoint; zero reproduces the polyline at that waypoint
 * @param options Sampling options
 * @return The samples; a polyline of fewer than two distinct waypoints is returned as its single point
 */
CornerBlendResult blendCorners(const Eigen::Ref<const Eigen::MatrixXd>& waypoints,
                               const Eigen::Ref<const Eigen::VectorXd>& radii,
                               const CornerBlendOptions& options = CornerBlendOptions{});

/**
 * @brief Blends the corners of a program of joint waypoints and returns the densified program
 * @details Every move instruction must hold a joint or state waypoint with the joint ids of the first one. Each move
 * instruction is replaced, in place in its composite, by the samples of the edge that ends at it: children of it
 * carrying unconstrained copies of its waypoint, followed by the instruction itself moved onto the curve. Every other
 * instruction and the nesting of the program are kept, so downstream tasks consume the result unchanged.
 * @param program The program
 * @param radii Blend radius per move instruction, in the order of flatten(moveFilter)
 * @param options Sampling options
 * @throws std::invalid_argument for an unsupported waypoint, mismatched joint ids or a wrong number of radii
 */
tesseract::command_language::CompositeInstruction
blendCorners(const tesseract::command_language::CompositeInstruction& program,
             const Eigen::Ref<const Eigen::VectorXd>& radii,
             const CornerBlendOptions& options = CornerBlendOptions{});

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_SIMPLE_CORNER_BLENDING_H
