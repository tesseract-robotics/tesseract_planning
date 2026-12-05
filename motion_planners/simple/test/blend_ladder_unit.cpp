/**
 * @file blend_ladder_unit.cpp
 * @brief Unit tests for the fallback ladder of a blended path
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
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/utils.h>
#include <tesseract/motion_planners/simple/blend_ladder.h>
#include <tesseract/motion_planners/simple/corner_blending.h>

using tesseract::motion_planners::BlendLadderOptions;
using tesseract::motion_planners::BlendLadderState;
using tesseract::motion_planners::BlendRung;
using tesseract::motion_planners::BlendRungPlan;

namespace
{
/** @brief A staircase of five waypoints with unit edges, so every corner is a right angle */
Eigen::MatrixXd staircase()
{
  Eigen::MatrixXd p(2, 5);
  p << 0, 1, 1, 2, 2, 0, 0, 1, 1, 2;
  return p;
}

/** @brief A program of state waypoints through the columns of p */
tesseract::command_language::CompositeInstruction program(const Eigen::MatrixXd& p)
{
  using namespace tesseract::command_language;
  const std::vector<tesseract::common::JointId> ids{ "j1", "j2" };
  CompositeInstruction ci("DEFAULT");
  for (Eigen::Index i = 0; i < p.cols(); ++i)
    ci.push_back(MoveInstruction(StateWaypoint(ids, p.col(i)), MoveInstructionType::FREESPACE, "DEFAULT"));
  return ci;
}

std::vector<bool> restAt(std::initializer_list<int> indices, std::size_t n)
{
  std::vector<bool> rest(n, false);
  for (const int i : indices)
    rest[static_cast<std::size_t>(i)] = true;
  return rest;
}
}  // namespace

TEST(TesseractMotionPlannersSimpleBlendLadderUnit, InitClampsAsTheBlendingDoes)  // NOLINT
{
  const Eigen::MatrixXd p = staircase();
  Eigen::VectorXd radii(5);
  radii << 0.2, 0.2, 0.8, 0.2, 0.2;
  const BlendLadderState state = tesseract::motion_planners::initBlendLadder(p, radii);

  EXPECT_EQ(state.rung, BlendRung::AS_PLANNED);
  // The ends are never blended, the radius of 0.8 is clamped to half of the unit edges
  Eigen::VectorXd expected(5);
  expected << 0, 0.2, 0.5, 0.2, 0;
  EXPECT_TRUE(state.planned_radii.isApprox(expected, 1e-12));
  EXPECT_EQ(state.local_radii, state.planned_radii);
  EXPECT_EQ(state.offending_edges, std::vector<bool>(4, false));

  EXPECT_ANY_THROW(tesseract::motion_planners::initBlendLadder(p, Eigen::VectorXd::Zero(4)));  // NOLINT
}

TEST(TesseractMotionPlannersSimpleBlendLadderUnit, WaypointIndicesFollowTheIdentity)  // NOLINT
{
  const Eigen::MatrixXd p = staircase();
  const auto ci = program(p);
  const Eigen::VectorXd radii = Eigen::VectorXd::Constant(5, 0.2);
  const auto blended = tesseract::motion_planners::blendCorners(ci, radii);
  const auto reference = tesseract::motion_planners::blendCorners(p, radii);

  const std::vector<std::size_t> indices = tesseract::motion_planners::getBlendedWaypointIndices(ci, blended);
  ASSERT_EQ(indices.size(), reference.waypoint_indices.size());
  for (std::size_t i = 0; i < indices.size(); ++i)
    EXPECT_EQ(static_cast<Eigen::Index>(indices[i]), reference.waypoint_indices[i]);

  // The polyline of a program is its joint positions
  EXPECT_TRUE(tesseract::motion_planners::getJointPolyline(ci).isApprox(p));

  // A program that is not the source of the blended one is rejected
  EXPECT_ANY_THROW(tesseract::motion_planners::getBlendedWaypointIndices(program(p), blended));  // NOLINT
}

TEST(TesseractMotionPlannersSimpleBlendLadderUnit, InvalidStepsMarkTheirEdges)  // NOLINT
{
  // Waypoints at samples 0, 10, 20, 30, 40
  const std::vector<std::size_t> waypoint_indices{ 0, 10, 20, 30, 40 };
  BlendLadderState state = tesseract::motion_planners::initBlendLadder(staircase(), Eigen::VectorXd::Zero(5));

  // A step inside edge 1 marks it only
  tesseract::motion_planners::markOffendingEdges(state, waypoint_indices, { 14 });
  EXPECT_EQ(state.offending_edges, std::vector<bool>({ false, true, false, false }));

  // The step from sample 29 to sample 30 reaches the sample of waypoint 3, which lies on edges 2 and 3
  tesseract::motion_planners::markOffendingEdges(state, waypoint_indices, { 29 });
  EXPECT_EQ(state.offending_edges, std::vector<bool>({ false, true, true, true }));

  // Steps past the end are clamped to the last sample; the marks accumulate
  tesseract::motion_planners::markOffendingEdges(state, waypoint_indices, { 0, 100 });
  EXPECT_EQ(state.offending_edges, std::vector<bool>({ true, true, true, true }));

  EXPECT_ANY_THROW(tesseract::motion_planners::markOffendingEdges(state, { 0, 10 }, { 1 }));  // NOLINT
}

TEST(TesseractMotionPlannersSimpleBlendLadderUnit, RungsGrowMoreConservative)  // NOLINT
{
  const Eigen::MatrixXd p = staircase();
  BlendLadderState state = tesseract::motion_planners::initBlendLadder(p, Eigen::VectorXd::Constant(5, 0.4));
  const BlendLadderOptions options;

  // Edge 2, between waypoints 2 and 3, is offending
  state.offending_edges = { false, false, true, false };

  BlendRungPlan plan = tesseract::motion_planners::stepBlendLadder(state, BlendRung::AS_PLANNED, options);
  EXPECT_EQ(plan.radii, state.planned_radii);
  EXPECT_EQ(plan.rest, restAt({ 0, 4 }, 5));

  plan = tesseract::motion_planners::stepBlendLadder(state, BlendRung::LOCAL_REDUCE, options);
  EXPECT_EQ(state.rung, BlendRung::LOCAL_REDUCE);
  Eigen::VectorXd expected(5);
  expected << 0, 0.4, 0.2, 0.2, 0;
  EXPECT_TRUE(plan.radii.isApprox(expected, 1e-12));
  EXPECT_EQ(plan.rest, restAt({ 0, 4 }, 5));

  plan = tesseract::motion_planners::stepBlendLadder(state, BlendRung::LOCAL_MINIMUM, options);
  expected << 0, 0.4, options.minimum_radius, options.minimum_radius, 0;
  EXPECT_TRUE(plan.radii.isApprox(expected, 1e-12));
  EXPECT_EQ(plan.rest, restAt({ 0, 4 }, 5));

  plan = tesseract::motion_planners::stepBlendLadder(state, BlendRung::GLOBAL_MINIMUM, options);
  expected << 0, options.minimum_radius, options.minimum_radius, options.minimum_radius, 0;
  EXPECT_TRUE(plan.radii.isApprox(expected, 1e-12));
  EXPECT_EQ(plan.rest, restAt({ 0, 4 }, 5));

  // Rung 4 stops at the waypoints of the offending edge and keeps the local radii elsewhere
  plan = tesseract::motion_planners::stepBlendLadder(state, BlendRung::PER_EDGE_LOCAL, options);
  expected << 0, 0.4, 0, 0, 0;
  EXPECT_TRUE(plan.radii.isApprox(expected, 1e-12));
  EXPECT_EQ(plan.rest, restAt({ 0, 2, 3, 4 }, 5));

  plan = tesseract::motion_planners::stepBlendLadder(state, BlendRung::PER_EDGE_GLOBAL, options);
  EXPECT_TRUE(plan.radii.isApprox(Eigen::VectorXd::Zero(5)));
  EXPECT_EQ(plan.rest, std::vector<bool>(5, true));
  EXPECT_EQ(state.rung, BlendRung::PER_EDGE_GLOBAL);
}

TEST(TesseractMotionPlannersSimpleBlendLadderUnit, UnknownOffenderActsEverywhere)  // NOLINT
{
  // When only the time parameterization failed, no edge is known to be offending and the local rungs act on all
  BlendLadderState state = tesseract::motion_planners::initBlendLadder(staircase(), Eigen::VectorXd::Constant(5, 0.4));
  const BlendRungPlan plan = tesseract::motion_planners::stepBlendLadder(state, BlendRung::LOCAL_REDUCE, {});
  Eigen::VectorXd expected(5);
  expected << 0, 0.2, 0.2, 0.2, 0;
  EXPECT_TRUE(plan.radii.isApprox(expected, 1e-12));

  // A stop as planned stays a stop, a tiny radius is not raised to the minimum
  Eigen::VectorXd radii(5);
  radii << 0, 0, 1e-6, 0.4, 0;
  state = tesseract::motion_planners::initBlendLadder(staircase(), radii);
  EXPECT_EQ(tesseract::motion_planners::stepBlendLadder(state, BlendRung::LOCAL_REDUCE, {}).radii(1), 0);
  EXPECT_NEAR(tesseract::motion_planners::stepBlendLadder(state, BlendRung::GLOBAL_MINIMUM, {}).radii(2), 1e-6, 1e-18);

  BlendLadderOptions bad;
  bad.reduction_factor = 1;
  EXPECT_ANY_THROW(tesseract::motion_planners::stepBlendLadder(state, BlendRung::LOCAL_REDUCE, bad));  // NOLINT
  bad = BlendLadderOptions{};
  bad.minimum_radius = 0;
  EXPECT_ANY_THROW(tesseract::motion_planners::stepBlendLadder(state, BlendRung::LOCAL_MINIMUM, bad));  // NOLINT
}

TEST(TesseractMotionPlannersSimpleBlendLadderUnit, RungNames)  // NOLINT
{
  EXPECT_EQ(tesseract::motion_planners::toString(BlendRung::AS_PLANNED), "as planned");
  EXPECT_EQ(tesseract::motion_planners::toString(BlendRung::PER_EDGE_GLOBAL), "per-edge global");
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
