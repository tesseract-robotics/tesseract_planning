/**
 * @file descartes_planner_tests.cpp
 * @brief This contains unit test for the tesseract descartes planner
 *
 * @author Levi Armstrong
 * @date September 16, 2019
 *
 * @copyright Copyright (c) 2019, Southwest Research Institute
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
#include <algorithm>
#include <gtest/gtest.h>
#include <iostream>
#include <set>
#include <stdexcept>
#include <tesseract/motion_planners/descartes/descartes_collision.h>
#include <descartes_light/edge_evaluators/euclidean_distance_edge_evaluator.h>
#include <tesseract/kinematics/utils.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/types.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/serialization.h>

#include <tesseract/kinematics/kinematic_group.h>

#include <tesseract/environment/environment.h>
#include <tesseract/environment/commands/add_link_command.h>
#include <tesseract/environment/commands/change_joint_position_limits_command.h>
#include <tesseract/geometry/impl/box.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/scene_graph/link.h>

#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/utils.h>

#include <tesseract/motion_planners/descartes/descartes_collision_cache.h>
#include <tesseract/motion_planners/descartes/descartes_collision_edge_evaluator.h>
#include <tesseract/motion_planners/descartes/descartes_joint_limits_state_evaluator.h>
#include <tesseract/motion_planners/descartes/descartes_motion_planner.h>
#include <tesseract/motion_planners/descartes/descartes_robot_sampler.h>
#include <tesseract/motion_planners/descartes/descartes_utils.h>
#include <tesseract/motion_planners/descartes/cereal_serialization.h>
#include <tesseract/motion_planners/descartes/profile/descartes_default_move_profile.h>
#include <tesseract/motion_planners/descartes/profile/descartes_ladder_graph_solver_profile.h>
#include <tesseract/motion_planners/simple/interpolation.h>
#include <tesseract/motion_planners/types.h>
#include <tesseract/motion_planners/utils.h>

using namespace tesseract::environment;
using namespace tesseract::scene_graph;
using namespace tesseract::collision;
using namespace tesseract::motion_planners;
using namespace tesseract::command_language;
using namespace tesseract::kinematics;
using namespace descartes_light;

static const bool DEBUG = false;
static const std::string DESCARTES_DEFAULT_NAMESPACE = "DescartesMotionPlannerTask";

class TesseractPlanningDescartesUnit : public ::testing::Test
{
protected:
  Environment::Ptr env_;
  tesseract::common::ManipulatorInfo manip;

  void SetUp() override
  {
    auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
    Environment::Ptr env = std::make_shared<Environment>();
    std::filesystem::path urdf_path(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.urdf")->getFilePath());
    std::filesystem::path srdf_path(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.srdf")->getFilePath());
    EXPECT_TRUE(env->init(urdf_path, srdf_path, locator));
    env_ = env;

    manip.tcp_frame = "tool0";
    manip.manipulator = "manipulator";
    manip.manipulator_ik_solver = "OPWInvKin";
    manip.working_frame = "base_link";
  }
};

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerFixedPoses)  // NOLINT
{
  // Specify a start waypoint
  CartesianWaypoint wp1{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, -.20, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };

  // Specify a end waypoint
  CartesianWaypoint wp2{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, .20, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::LINEAR, "TEST_PROFILE", manip);

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::LINEAR, "TEST_PROFILE", manip);

  // Create a program
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto solver_profile = std::make_shared<DescartesLadderGraphSolverProfileD>();
  solver_profile->num_threads = 1;

  auto move_profile = std::make_shared<DescartesDefaultMoveProfileD>();

  // Serialization
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile, DescartesLadderGraphSolverProfileD>(
      solver_profile, "descartes_solver_profile");
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile, DescartesDefaultMoveProfileD>(
      move_profile,
      "descartes_"
      "move_"
      "profile");

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
  profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  // Create Planner
  DescartesMotionPlannerD single_descartes_planner(DESCARTES_DEFAULT_NAMESPACE);

  // Create Planning Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env_;
  request.profiles = profiles;

  PlannerResponse single_planner_response = single_descartes_planner.solve(request);
  EXPECT_TRUE(&single_planner_response);

  CompositeInstruction official_results = single_planner_response.results;

  for (int i = 0; i < 10; ++i)
  {
    DescartesMotionPlannerD descartes_planner(DESCARTES_DEFAULT_NAMESPACE);
    solver_profile->num_threads = 4;

    PlannerResponse planner_response = descartes_planner.solve(request);

    if (DEBUG)
    {
      std::cout << "Request Instructions:\n";
      request.instructions.print();
      std::cout << "Single Planner Response Results:\n";
      single_planner_response.results.print();
      std::cout << "Threaded Planner Response Results:\n";
      planner_response.results.print();
    }

    EXPECT_TRUE(&planner_response);
    EXPECT_EQ(official_results.size(), planner_response.results.size());
    for (CompositeInstruction::size_type j = 0; j < official_results.size(); ++j)
    {
      if (official_results[j].isCompositeInstruction())  //
      {
        const auto& sub_official = official_results[j].as<CompositeInstruction>();
        const auto& sub = interpolated_program[j].as<CompositeInstruction>();
        for (std::size_t k = 0; k < sub.size(); ++k)
        {
          if (sub_official[k].isCompositeInstruction())
          {
            EXPECT_TRUE(false);
          }
          else if (sub_official[k].isMoveInstruction())
          {
            const auto& mv_official = sub_official[k].as<MoveInstructionPoly>();
            const auto& mv = sub[k].as<MoveInstructionPoly>();
            EXPECT_TRUE(getJointPosition(mv_official.getWaypoint()).isApprox(getJointPosition(mv.getWaypoint()), 1e-5));
          }
        }
      }
      else if (official_results[j].isMoveInstruction())
      {
        const auto& mv_official = official_results[j].as<MoveInstructionPoly>();
        const auto& mv = planner_response.results[j].as<MoveInstructionPoly>();
        EXPECT_TRUE(getJointPosition(mv_official.getWaypoint()).isApprox(getJointPosition(mv.getWaypoint()), 1e-5));
      }
    }
  }
}

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerReportsFailedVertices)  // NOLINT
{
  // The end pose is out of the robot's reach, so the graph cannot be built.
  CartesianWaypoint wp1{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, -.20, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };
  CartesianWaypoint wp2{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(5.0, .20, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };

  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(MoveInstruction(wp1, MoveInstructionType::LINEAR, "TEST_PROFILE", manip));
  program.push_back(MoveInstruction(wp2, MoveInstructionType::LINEAR, "TEST_PROFILE", manip));

  auto solver_profile = std::make_shared<DescartesLadderGraphSolverProfileD>();
  solver_profile->num_threads = 1;
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", std::make_shared<DescartesDefaultMoveProfileD>());
  profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  PlannerRequest request;
  request.instructions = program;
  request.env = env_;
  request.profiles = profiles;

  DescartesMotionPlannerD planner(DESCARTES_DEFAULT_NAMESPACE);
  const PlannerResponse response = planner.solve(request);
  EXPECT_FALSE(response.successful);
  EXPECT_EQ(response.message.rfind("Failed to build graph", 0), 0) << response.message;
  // The unreachable waypoint (index 1 of 2) is named with just why it failed, not the sampler's pose dump.
  EXPECT_NE(response.message.find("Failed vertices (1/2):\n  [1] Descartes vertex failure: No IK solutions were "
                                  "found."),
            std::string::npos)
      << response.message;
  EXPECT_EQ(response.message.find("Target Pose"), std::string::npos) << response.message;
  EXPECT_NE(response.message.find("Failed edges (1): 0->1"), std::string::npos) << response.message;
}

/** @brief A waypoint sampler that is not a DescartesRobotSampler: it finds no state and describes itself. */
class NoStateSampler : public descartes_light::WaypointSampler<double>
{
public:
  std::vector<descartes_light::StateSample<double>> sample() const override { return {}; }
  void print(std::ostream& os) const override { os << "NoStateSampler: no states by design"; }
};

/** @brief The default move profile, with every waypoint sampled by NoStateSampler. */
class NoStateMoveProfile : public DescartesDefaultMoveProfileD
{
public:
  std::unique_ptr<descartes_light::WaypointSampler<double>>
  createWaypointSampler(const MoveInstructionPoly& /*move_instruction*/,
                        const tesseract::common::ManipulatorInfo& /*composite_manip_info*/,
                        const std::shared_ptr<const Environment>& /*env*/,
                        DescartesCollisionCacheD& /*collision_cache*/) const override
  {
    return std::make_unique<NoStateSampler>();
  }
};

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerReportsAnySamplersFailure)  // NOLINT
{
  // A sampler of another kind than DescartesRobotSampler is reported by what it prints.
  CartesianWaypoint wp1{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, -.20, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };
  CartesianWaypoint wp2{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, .20, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };

  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(MoveInstruction(wp1, MoveInstructionType::LINEAR, "TEST_PROFILE", manip));
  program.push_back(MoveInstruction(wp2, MoveInstructionType::LINEAR, "TEST_PROFILE", manip));

  auto solver_profile = std::make_shared<DescartesLadderGraphSolverProfileD>();
  solver_profile->num_threads = 1;
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", std::make_shared<NoStateMoveProfile>());
  profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  PlannerRequest request;
  request.instructions = program;
  request.env = env_;
  request.profiles = profiles;

  DescartesMotionPlannerD planner(DESCARTES_DEFAULT_NAMESPACE);
  const PlannerResponse response = planner.solve(request);
  EXPECT_FALSE(response.successful);
  EXPECT_NE(response.message.find("Failed vertices (2/2):\n  [0] NoStateSampler: no states by design\n  [1] "
                                  "NoStateSampler: no states by design"),
            std::string::npos)
      << response.message;
}

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerAxialSymetric)  // NOLINT
{
  // Specify a start waypoint
  CartesianWaypoint wp1{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, -.20, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };

  // Specify a end waypoint
  CartesianWaypoint wp2{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, .20, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::LINEAR, "TEST_PROFILE", manip);

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::LINEAR, "TEST_PROFILE", manip);

  // Create a program
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto solver_profile = std::make_shared<DescartesLadderGraphSolverProfileD>();
  solver_profile->num_threads = 1;

  auto move_profile = std::make_shared<DescartesDefaultMoveProfileD>();

  // Make this a tool z-axis free sampler
  move_profile->target_pose_fixed = false;
  move_profile->target_pose_sample_axis = Eigen::Vector3d(0, 0, 1);
  move_profile->target_pose_sample_resolution = M_PI_4;

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
  profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  // Create Planner
  DescartesMotionPlannerD single_descartes_planner(DESCARTES_DEFAULT_NAMESPACE);

  // Create Planning Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env_;
  request.profiles = profiles;

  PlannerResponse single_planner_response = single_descartes_planner.solve(request);
  EXPECT_TRUE(&single_planner_response);

  CompositeInstruction official_results = single_planner_response.results;

  for (int i = 0; i < 10; ++i)
  {
    DescartesMotionPlannerD descartes_planner(DESCARTES_DEFAULT_NAMESPACE);
    solver_profile->num_threads = 4;

    PlannerResponse planner_response = descartes_planner.solve(request);
    EXPECT_TRUE(&planner_response);
    EXPECT_TRUE(official_results.size() == planner_response.results.size());
    for (CompositeInstruction::size_type j = 0; j < official_results.size(); ++j)
    {
      if (official_results[j].isCompositeInstruction())
      {
        const auto& sub_official = official_results[j].as<CompositeInstruction>();
        const auto& sub = planner_response.results[j].as<CompositeInstruction>();
        for (std::size_t k = 0; k < sub.size(); ++k)
        {
          if (sub_official[k].isCompositeInstruction())
          {
            EXPECT_TRUE(false);
          }
          else if (sub_official[k].isMoveInstruction())
          {
            const auto& mv_official = sub_official[k].as<MoveInstructionPoly>();
            const auto& mv = sub[k].as<MoveInstructionPoly>();
            EXPECT_TRUE(getJointPosition(mv_official.getWaypoint()).isApprox(getJointPosition(mv.getWaypoint()), 1e-5));
          }
        }
      }
      else if (official_results[j].isMoveInstruction())
      {
        const auto& mv_official = official_results[j].as<MoveInstructionPoly>();
        const auto& mv = planner_response.results[j].as<MoveInstructionPoly>();
        EXPECT_TRUE(getJointPosition(mv_official.getWaypoint()).isApprox(getJointPosition(mv.getWaypoint()), 1e-5));
      }
    }
  }
}

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerCollisionEdgeEvaluator)  // NOLINT
{
  // Specify a start waypoint
  CartesianWaypoint wp1{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, -.10, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };

  // Specify a end waypoint
  CartesianWaypoint wp2{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, .10, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::LINEAR, "TEST_PROFILE", manip);

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::LINEAR, "TEST_PROFILE", manip);

  // Create a program
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 2);

  // Create Profiles
  auto solver_profile = std::make_shared<DescartesLadderGraphSolverProfileD>();
  solver_profile->num_threads = 1;

  auto move_profile = std::make_shared<DescartesDefaultMoveProfileD>();

  // Make this a tool z-axis free sampler
  move_profile->target_pose_fixed = false;
  move_profile->target_pose_sample_axis = Eigen::Vector3d(0, 0, 1);
  move_profile->target_pose_sample_resolution = 60 * M_PI * 180.0;

  // Add collision edge evaluator
  move_profile->enable_edge_collision = true;

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);

  // Create Planning Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env_;
  request.profiles = profiles;

  // Create Planner
  DescartesMotionPlannerD single_descartes_planner(DESCARTES_DEFAULT_NAMESPACE);

  PlannerResponse single_planner_response = single_descartes_planner.solve(request);
  EXPECT_TRUE(&single_planner_response);

  CompositeInstruction official_results = single_planner_response.results;

  for (int i = 0; i < 10; ++i)
  {
    DescartesMotionPlannerD descartes_planner(DESCARTES_DEFAULT_NAMESPACE);
    solver_profile->num_threads = 4;

    PlannerResponse planner_response = descartes_planner.solve(request);
    EXPECT_TRUE(&planner_response);
    EXPECT_TRUE(official_results.size() == planner_response.results.size());
    for (CompositeInstruction::size_type j = 0; j < official_results.size(); ++j)
    {
      if (official_results[j].isCompositeInstruction())
      {
        const auto& sub_official = official_results[j].as<CompositeInstruction>();
        const auto& sub = planner_response.results[j].as<CompositeInstruction>();
        for (std::size_t k = 0; k < sub.size(); ++k)
        {
          if (sub_official[k].isCompositeInstruction())
          {
            EXPECT_TRUE(false);
          }
          else if (sub_official[k].isMoveInstruction())
          {
            const auto& mv_official = sub_official[k].as<MoveInstructionPoly>();
            const auto& mv = sub[k].as<MoveInstructionPoly>();
            EXPECT_TRUE(getJointPosition(mv_official.getWaypoint()).isApprox(getJointPosition(mv.getWaypoint()), 1e-5));
          }
        }
      }
      else if (official_results[j].isMoveInstruction())
      {
        const auto& mv_official = official_results[j].as<MoveInstructionPoly>();
        const auto& mv = planner_response.results[j].as<MoveInstructionPoly>();
        EXPECT_TRUE(getJointPosition(mv_official.getWaypoint()).isApprox(getJointPosition(mv.getWaypoint()), 1e-5));
      }
    }
  }
}

TEST_F(TesseractPlanningDescartesUnit, DescartesCollisionCacheSharesEqualRequests)  // NOLINT
{
  DescartesCollisionCacheD cache(env_);
  // Two instances of one group, as two instructions each create their own
  auto manip_a = env_->getKinematicGroup(manip.manipulator, manip.manipulator_ik_solver);
  auto manip_b = env_->getKinematicGroup(manip.manipulator, manip.manipulator_ik_solver);
  const ContactManagerConfig contact_manager_config{ 0.025 };
  const CollisionCheckConfig collision_check_config;

  auto collision = cache.getCollision(manip_a, contact_manager_config, collision_check_config, false);
  ASSERT_NE(collision, nullptr);
  EXPECT_EQ(cache.getCollision(manip_b, contact_manager_config, collision_check_config, false), collision);
  EXPECT_EQ(cache.collisionCount(), 1);

  // Any difference in what the collision object checks gives a new one
  EXPECT_NE(cache.getCollision(manip_a, ContactManagerConfig{ 0.05 }, collision_check_config, false), collision);
  CollisionCheckConfig lvs_config;
  lvs_config.type = CollisionEvaluatorType::LVS_DISCRETE;
  EXPECT_NE(cache.getCollision(manip_a, contact_manager_config, lvs_config, false), collision);
  EXPECT_NE(cache.getCollision(manip_a, contact_manager_config, collision_check_config, true), collision);
  EXPECT_EQ(cache.collisionCount(), 4);

  auto edge_evaluator = cache.getEdgeEvaluator(manip_a, contact_manager_config, collision_check_config, false, false);
  ASSERT_NE(edge_evaluator, nullptr);
  EXPECT_EQ(cache.getEdgeEvaluator(manip_b, contact_manager_config, collision_check_config, false, false),
            edge_evaluator);
  EXPECT_EQ(cache.edgeEvaluatorCount(), 1);

  EXPECT_NE(cache.getEdgeEvaluator(manip_a, contact_manager_config, collision_check_config, true, false),
            edge_evaluator);
  EXPECT_NE(cache.getEdgeEvaluator(manip_a, contact_manager_config, lvs_config, false, false), edge_evaluator);
  EXPECT_EQ(cache.edgeEvaluatorCount(), 3);

  // Collision objects and edge evaluators are counted apart
  EXPECT_EQ(cache.collisionCount(), 4);
}

/** @brief Records how many collision objects and edge evaluators the solve's cache holds after each call */
struct CollisionCacheRecord
{
  std::vector<std::size_t> collision_counts;
  std::vector<std::size_t> edge_evaluator_counts;
};

/** @brief The default move profile, recording the solve's collision cache after each call */
class RecordingMoveProfile : public DescartesDefaultMoveProfileD
{
public:
  explicit RecordingMoveProfile(std::shared_ptr<CollisionCacheRecord> record) : record_(std::move(record)) {}

  std::unique_ptr<descartes_light::WaypointSampler<double>>
  createWaypointSampler(const MoveInstructionPoly& move_instruction,
                        const tesseract::common::ManipulatorInfo& composite_manip_info,
                        const std::shared_ptr<const Environment>& env,
                        DescartesCollisionCacheD& collision_cache) const override
  {
    auto sampler = DescartesDefaultMoveProfileD::createWaypointSampler(
        move_instruction, composite_manip_info, env, collision_cache);
    record_->collision_counts.push_back(collision_cache.collisionCount());
    return sampler;
  }

  std::unique_ptr<descartes_light::EdgeEvaluator<double>>
  createEdgeEvaluator(const MoveInstructionPoly& move_instruction,
                      const tesseract::common::ManipulatorInfo& composite_manip_info,
                      const std::shared_ptr<const Environment>& env,
                      DescartesCollisionCacheD& collision_cache) const override
  {
    auto evaluator =
        DescartesDefaultMoveProfileD::createEdgeEvaluator(move_instruction, composite_manip_info, env, collision_cache);
    record_->edge_evaluator_counts.push_back(collision_cache.edgeEvaluatorCount());
    return evaluator;
  }

private:
  std::shared_ptr<CollisionCacheRecord> record_;
};

/** @brief The default move profile, building its collision objects per waypoint and edge as before the cache */
class PerWaypointCollisionMoveProfile : public DescartesDefaultMoveProfileD
{
public:
  std::unique_ptr<descartes_light::WaypointSampler<double>>
  createWaypointSampler(const MoveInstructionPoly& move_instruction,
                        const tesseract::common::ManipulatorInfo& composite_manip_info,
                        const std::shared_ptr<const Environment>& env,
                        DescartesCollisionCacheD& /*collision_cache*/) const override
  {
    DescartesCollisionCacheD own_cache(env);
    return DescartesDefaultMoveProfileD::createWaypointSampler(move_instruction, composite_manip_info, env, own_cache);
  }

  std::unique_ptr<descartes_light::EdgeEvaluator<double>>
  createEdgeEvaluator(const MoveInstructionPoly& move_instruction,
                      const tesseract::common::ManipulatorInfo& composite_manip_info,
                      const std::shared_ptr<const Environment>& env,
                      DescartesCollisionCacheD& /*collision_cache*/) const override
  {
    DescartesCollisionCacheD own_cache(env);
    return DescartesDefaultMoveProfileD::createEdgeEvaluator(move_instruction, composite_manip_info, env, own_cache);
  }
};

/** @brief A raster pass along y with tool z free, interpolated to many Cartesian waypoints */
static CompositeInstruction createRasterProgram(const tesseract::common::ManipulatorInfo& manip,
                                                const std::shared_ptr<const Environment>& env)
{
  CartesianWaypoint wp1{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, -.20, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };
  CartesianWaypoint wp2{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, .20, 0.8) *
                         Eigen::Quaterniond(0, 0, -1.0, 0) };

  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(MoveInstruction(wp1, MoveInstructionType::LINEAR, "TEST_PROFILE", manip));
  program.push_back(MoveInstruction(wp2, MoveInstructionType::LINEAR, "TEST_PROFILE", manip));

  CompositeInstruction interpolated = generateInterpolatedProgram(program, env, 3.14, 1.0, 3.14, 10);
  // The planner looks the solver profile up by the composite's profile
  interpolated.setProfile("TEST_PROFILE");
  return interpolated;
}

/** @brief Vertex and edge collision on, tool z sampled in quarter turns */
static void configureCollisionProfile(DescartesDefaultMoveProfileD& profile)
{
  profile.target_pose_fixed = false;
  profile.enable_collision = true;
  profile.enable_edge_collision = true;
}

/** @brief Every joint position of a planner result, in order */
static std::vector<Eigen::VectorXd> getJointPositions(const CompositeInstruction& results)
{
  std::vector<Eigen::VectorXd> positions;
  for (const auto& instruction : results.flatten(&moveFilter))
    positions.push_back(getJointPosition(instruction.get().as<MoveInstructionPoly>().getWaypoint()));
  return positions;
}

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerSharesCollisionAcrossWaypoints)  // NOLINT
{
  auto record = std::make_shared<CollisionCacheRecord>();
  auto move_profile = std::make_shared<RecordingMoveProfile>(record);
  configureCollisionProfile(*move_profile);

  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);

  PlannerRequest request;
  request.instructions = createRasterProgram(manip, env_);
  request.env = env_;
  request.profiles = profiles;

  DescartesMotionPlannerD planner(DESCARTES_DEFAULT_NAMESPACE);
  const PlannerResponse response = planner.solve(request);
  ASSERT_TRUE(response.successful) << response.message;

  // Every waypoint and edge of the solve shares one collision object and one edge evaluator
  const std::size_t num_waypoints = getJointPositions(response.results).size();
  ASSERT_EQ(record->collision_counts.size(), num_waypoints);
  ASSERT_EQ(record->edge_evaluator_counts.size(), num_waypoints - 1);
  for (const std::size_t count : record->collision_counts)
    EXPECT_EQ(count, 1);
  for (const std::size_t count : record->edge_evaluator_counts)
    EXPECT_EQ(count, 1);
}

/** @brief Threads the ladder graph solver samples and evaluates edges with in the multi-threaded tests */
static constexpr int NUM_THREADS = 4;

/**
 * @brief Relative tolerance under which two plans' joint positions count as equal (Eigen isApprox, unitless)
 * @details The same tolerance the other plan comparisons in this file use; equal plans differ only by round-off.
 */
static constexpr double JOINT_POSITION_TOLERANCE = 1e-5;

/** @brief Edge length of the obstacle box [m] */
static constexpr double OBSTACLE_SIZE = 0.1;

/**
 * @brief Center of the obstacle box in base_link [m]
 * @details Found by a grid search over box positions: here the box touches link_5 in the wrist configuration the
 * obstacle-free plan takes (joint 4 near -pi) while the tool is near the raster's end at y = 0.2, and leaves the other
 * wrist configuration (joint 4 near 0) free, so the raster stays plannable but on a different plan.
 */
static const Eigen::Vector3d OBSTACLE_CENTER(0.8, 0.1, 1.1);

/**
 * @brief Longest joint-space step [rad] the edge collision check takes along an edge
 * @details A wrist flip moves joint 4 by about pi, so it is checked in about 60 states.
 */
static constexpr double EDGE_LONGEST_VALID_SEGMENT_LENGTH = 0.05;

/** @brief A copy of the environment with the obstacle box fixed to base_link */
static std::shared_ptr<const Environment> createObstacleEnvironment(const Environment& env)
{
  std::shared_ptr<Environment> obstacle_env = env.clone();

  tesseract::scene_graph::Link link("obstacle_box");
  auto collision = std::make_shared<tesseract::scene_graph::Collision>();
  collision->origin = Eigen::Isometry3d::Identity();
  collision->origin.translation() = OBSTACLE_CENTER;
  collision->geometry = std::make_shared<tesseract::geometry::Box>(OBSTACLE_SIZE, OBSTACLE_SIZE, OBSTACLE_SIZE);
  link.collision.push_back(collision);

  tesseract::scene_graph::Joint joint("obstacle_box_joint");
  joint.parent_link_id = "base_link";
  joint.child_link_id = link.getId();
  joint.type = tesseract::scene_graph::JointType::FIXED;

  if (!obstacle_env->applyCommand(std::make_shared<AddLinkCommand>(link, joint)))
    throw std::runtime_error("Failed to add the obstacle box");

  return obstacle_env;
}

/** @brief How the collision checks of a plan past the obstacle are configured */
struct ObstacleCheck
{
  /** @brief Cost contacts by their distance instead of rejecting them; required without the vertex check */
  bool allow_collision{ false };
  /** @brief Check the IK samples for collision */
  bool vertex_collision{ true };
  /** @brief Check edges for collision; the edge check also checks the edge's end states */
  bool edge_collision{ true };
};

/** @brief The configured collision checks, edges checked along their length, tool z sampled in quarter turns */
static void configureObstacleProfile(DescartesDefaultMoveProfileD& profile, const ObstacleCheck& check)
{
  configureCollisionProfile(profile);
  profile.allow_collision = check.allow_collision;
  profile.enable_collision = check.vertex_collision;
  profile.enable_edge_collision = check.edge_collision;
  profile.edge_collision_check_config.type = CollisionEvaluatorType::LVS_DISCRETE;
  profile.edge_collision_check_config.longest_valid_segment_length = EDGE_LONGEST_VALID_SEGMENT_LENGTH;
}

/** @brief How many IK samples and edges the collision checks of a profile find in contact */
struct ContactCounts
{
  /** @brief IK samples in contact, over all waypoints */
  std::size_t vertices{ 0 };
  /** @brief Edges in contact between contact-free samples of consecutive waypoints */
  std::size_t edges{ 0 };
};

/**
 * @brief Count the contacts the profile's vertex and edge checks find along the program
 * @details Samples every waypoint without collision checking, then checks each sample with the profile's vertex
 * configuration and each edge between contact-free samples with its edge configuration. With allow_collision these are
 * the samples and edges the planner costs by their distance instead of rejecting.
 */
static ContactCounts countContacts(const DescartesDefaultMoveProfileD& profile,
                                   const CompositeInstruction& program,
                                   const std::shared_ptr<const Environment>& env)
{
  DescartesDefaultMoveProfileD unchecked;
  unchecked.target_pose_fixed = profile.target_pose_fixed;
  unchecked.enable_collision = false;
  unchecked.allow_collision = true;

  DescartesCollisionCacheD cache(env);
  ContactCounts counts;
  ContactResultMap contact_results;
  tesseract::common::LinkIdTransformMap transforms;
  std::vector<std::shared_ptr<const descartes_light::State<double>>> previous;
  for (const auto& instruction : program.flatten(&moveFilter))
  {
    const auto& move_instruction = instruction.get().as<MoveInstructionPoly>();
    const tesseract::common::ManipulatorInfo manip_info =
        program.getManipulatorInfo().getCombined(move_instruction.getManipulatorInfo());
    auto group = env->getKinematicGroup(manip_info.manipulator, manip_info.manipulator_ik_solver);
    auto collision =
        cache.getCollision(group, profile.vertex_contact_manager_config, profile.vertex_collision_check_config, false);
    auto edge_evaluator = cache.getEdgeEvaluator(
        group, profile.edge_contact_manager_config, profile.edge_collision_check_config, false, false);

    std::vector<std::shared_ptr<const descartes_light::State<double>>> current;
    const auto sampler = unchecked.createWaypointSampler(move_instruction, program.getManipulatorInfo(), env, cache);
    for (const auto& sample : sampler->sample())
    {
      if (collision->validate(contact_results, transforms, sample.state->values))
        current.push_back(sample.state);
      else
        ++counts.vertices;
    }

    for (const auto& start : previous)
    {
      for (const auto& end : current)
      {
        if (!edge_evaluator->evaluate(*start, *end).first)
          ++counts.edges;
      }
    }
    previous = std::move(current);
  }
  return counts;
}

/** @brief Plan the raster past the obstacle with per-waypoint and with shared collision objects, expect equal plans */
static void expectSharedMatchesPerWaypoint(const tesseract::common::ManipulatorInfo& manip,
                                           const std::shared_ptr<const Environment>& free_env,
                                           const ObstacleCheck& check)
{
  const std::shared_ptr<const Environment> env = createObstacleEnvironment(*free_env);

  auto solver_profile = std::make_shared<DescartesLadderGraphSolverProfileD>();
  solver_profile->num_threads = NUM_THREADS;

  auto shared_profile = std::make_shared<DescartesDefaultMoveProfileD>();
  configureObstacleProfile(*shared_profile, check);
  auto per_waypoint_profile = std::make_shared<PerWaypointCollisionMoveProfile>();
  configureObstacleProfile(*per_waypoint_profile, check);

  auto shared_profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  shared_profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", shared_profile);
  shared_profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);
  auto per_waypoint_profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  per_waypoint_profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", per_waypoint_profile);
  per_waypoint_profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  PlannerRequest request;
  request.instructions = createRasterProgram(manip, env);
  request.env = env;

  // Equal plans prove nothing unless the obstacle puts samples and edges in contact
  const ContactCounts contacts = countContacts(*per_waypoint_profile, request.instructions, env);
  if (check.vertex_collision)
  {
    EXPECT_GT(contacts.vertices, 0);
  }
  if (check.edge_collision)
  {
    EXPECT_GT(contacts.edges, 0);
  }
  std::cout << "samples in contact: " << contacts.vertices << ", edges in contact: " << contacts.edges << '\n';

  DescartesMotionPlannerD planner(DESCARTES_DEFAULT_NAMESPACE);
  request.profiles = per_waypoint_profiles;
  const PlannerResponse per_waypoint_response = planner.solve(request);
  ASSERT_TRUE(per_waypoint_response.successful) << per_waypoint_response.message;
  const std::vector<Eigen::VectorXd> expected = getJointPositions(per_waypoint_response.results);

  // The contacts steer the plan: without the obstacle it is a different one
  request.env = free_env;
  const PlannerResponse free_response = planner.solve(request);
  ASSERT_TRUE(free_response.successful) << free_response.message;
  const std::vector<Eigen::VectorXd> free_positions = getJointPositions(free_response.results);
  ASSERT_EQ(free_positions.size(), expected.size());
  bool differs = false;
  for (std::size_t j = 0; j < expected.size(); ++j)
    differs = differs || !free_positions[j].isApprox(expected[j], JOINT_POSITION_TOLERANCE);
  EXPECT_TRUE(differs);

  // Sharing the collision objects must not change the plan, with several threads sampling and evaluating at once
  request.env = env;
  request.profiles = shared_profiles;
  for (int i = 0; i < 10; ++i)
  {
    const PlannerResponse shared_response = planner.solve(request);
    ASSERT_TRUE(shared_response.successful) << shared_response.message;
    const std::vector<Eigen::VectorXd> actual = getJointPositions(shared_response.results);
    ASSERT_EQ(actual.size(), expected.size());
    for (std::size_t j = 0; j < expected.size(); ++j)
      EXPECT_TRUE(actual[j].isApprox(expected[j], JOINT_POSITION_TOLERANCE)) << "waypoint " << j;
  }
}

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerSharedCollisionMatchesPerWaypoint)  // NOLINT
{
  expectSharedMatchesPerWaypoint(manip, env_, ObstacleCheck{});
}

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerSharedCollisionMatchesPerWaypointAllowCollision)  // NOLINT
{
  // allow_collision costs samples by their distance (CLOSEST) and edges by their penetration instead of rejecting them
  expectSharedMatchesPerWaypoint(manip, env_, ObstacleCheck{ true, true, true });
}

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerSharedCollisionMatchesPerWaypointVertexOnly)  // NOLINT
{
  // Without the edge check, which also checks the edge's end states, the plan rests on the vertex check alone
  expectSharedMatchesPerWaypoint(manip, env_, ObstacleCheck{ false, true, false });
}

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerSharedCollisionMatchesPerWaypointEdgeOnly)  // NOLINT
{
  // Without the vertex check, which removes the end states in contact, the plan rests on the edge costs alone
  expectSharedMatchesPerWaypoint(manip, env_, ObstacleCheck{ true, false, true });
}

/** @brief The collision objects a solve's profile checked with, one entry per waypoint and one per edge */
struct CollisionObjectRecord
{
  std::vector<std::shared_ptr<DescartesCollision>> collisions;
  std::vector<std::shared_ptr<DescartesCollisionEdgeEvaluatorD>> edge_evaluators;

  /** @brief The contact managers all distinct recorded objects cloned */
  std::size_t contactManagerCount() const
  {
    const std::set<std::shared_ptr<DescartesCollision>> distinct_collisions(collisions.begin(), collisions.end());
    const std::set<std::shared_ptr<DescartesCollisionEdgeEvaluatorD>> distinct_edge_evaluators(edge_evaluators.begin(),
                                                                                               edge_evaluators.end());
    std::size_t count{ 0 };
    for (const auto& collision : distinct_collisions)
      count += collision->contactManagerCount();
    for (const auto& edge_evaluator : distinct_edge_evaluators)
      count += edge_evaluator->contactManagerCount();
    return count;
  }
};

/**
 * @brief The default move profile, recording the collision objects of each waypoint and edge
 * @details With per_waypoint, every waypoint and edge builds its own objects from a cache of its own, as every
 * waypoint and edge did before the solve shared one cache.
 */
class CollisionObjectRecordingMoveProfile : public DescartesDefaultMoveProfileD
{
public:
  CollisionObjectRecordingMoveProfile(std::shared_ptr<CollisionObjectRecord> record, bool per_waypoint)
    : record_(std::move(record)), per_waypoint_(per_waypoint)
  {
  }

  std::unique_ptr<descartes_light::WaypointSampler<double>>
  createWaypointSampler(const MoveInstructionPoly& move_instruction,
                        const tesseract::common::ManipulatorInfo& composite_manip_info,
                        const std::shared_ptr<const Environment>& env,
                        DescartesCollisionCacheD& collision_cache) const override
  {
    DescartesCollisionCacheD own_cache(env);
    DescartesCollisionCacheD& cache = per_waypoint_ ? own_cache : collision_cache;
    auto sampler =
        DescartesDefaultMoveProfileD::createWaypointSampler(move_instruction, composite_manip_info, env, cache);
    // The cache hands back the object the sampler was built with
    record_->collisions.push_back(cache.getCollision(getGroup(move_instruction, composite_manip_info, *env),
                                                     vertex_contact_manager_config,
                                                     vertex_collision_check_config,
                                                     debug));
    return sampler;
  }

  std::unique_ptr<descartes_light::EdgeEvaluator<double>>
  createEdgeEvaluator(const MoveInstructionPoly& move_instruction,
                      const tesseract::common::ManipulatorInfo& composite_manip_info,
                      const std::shared_ptr<const Environment>& env,
                      DescartesCollisionCacheD& collision_cache) const override
  {
    DescartesCollisionCacheD own_cache(env);
    DescartesCollisionCacheD& cache = per_waypoint_ ? own_cache : collision_cache;
    auto evaluator =
        DescartesDefaultMoveProfileD::createEdgeEvaluator(move_instruction, composite_manip_info, env, cache);
    record_->edge_evaluators.push_back(cache.getEdgeEvaluator(getGroup(move_instruction, composite_manip_info, *env),
                                                              edge_contact_manager_config,
                                                              edge_collision_check_config,
                                                              allow_collision,
                                                              debug));
    return evaluator;
  }

private:
  std::shared_ptr<CollisionObjectRecord> record_;
  bool per_waypoint_;

  static std::shared_ptr<const KinematicGroup> getGroup(const MoveInstructionPoly& move_instruction,
                                                        const tesseract::common::ManipulatorInfo& composite_manip_info,
                                                        const Environment& env)
  {
    const tesseract::common::ManipulatorInfo manip_info =
        composite_manip_info.getCombined(move_instruction.getManipulatorInfo());
    return env.getKinematicGroup(manip_info.manipulator, manip_info.manipulator_ik_solver);
  }
};

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerContactManagersBoundedByThreads)  // NOLINT
{
  // A solve clones the contact manager once per thread per shared object, not once per waypoint and edge
  auto solver_profile = std::make_shared<DescartesLadderGraphSolverProfileD>();
  solver_profile->num_threads = NUM_THREADS;

  auto solve = [&](bool per_waypoint) {
    auto record = std::make_shared<CollisionObjectRecord>();
    auto move_profile = std::make_shared<CollisionObjectRecordingMoveProfile>(record, per_waypoint);
    configureCollisionProfile(*move_profile);

    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
    profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

    PlannerRequest request;
    request.instructions = createRasterProgram(manip, env_);
    request.env = env_;
    request.profiles = profiles;

    DescartesMotionPlannerD planner(DESCARTES_DEFAULT_NAMESPACE);
    const PlannerResponse response = planner.solve(request);
    EXPECT_TRUE(response.successful) << response.message;
    return record;
  };

  const auto shared = solve(false);
  const std::size_t num_waypoints = shared->collisions.size();
  ASSERT_GT(num_waypoints, 2);
  ASSERT_EQ(shared->edge_evaluators.size(), num_waypoints - 1);

  // One vertex object and one edge evaluator, each with at most one contact manager per thread
  const auto max_managers = static_cast<std::size_t>(NUM_THREADS);
  for (const auto& collision : shared->collisions)
  {
    EXPECT_EQ(collision, shared->collisions.front());
    EXPECT_GE(collision->contactManagerCount(), 1);
    EXPECT_LE(collision->contactManagerCount(), max_managers);
  }
  for (const auto& edge_evaluator : shared->edge_evaluators)
  {
    EXPECT_EQ(edge_evaluator, shared->edge_evaluators.front());
    EXPECT_GE(edge_evaluator->contactManagerCount(), 1);
    EXPECT_LE(edge_evaluator->contactManagerCount(), max_managers);
  }
  const std::size_t shared_managers = shared->contactManagerCount();
  EXPECT_LE(shared_managers, 2 * max_managers);

  // Built per waypoint and edge, every sampler clones at least one manager and every edge evaluator too
  const auto per_waypoint = solve(true);
  ASSERT_EQ(per_waypoint->collisions.size(), num_waypoints);
  const std::size_t per_waypoint_managers = per_waypoint->contactManagerCount();
  EXPECT_GE(per_waypoint_managers, (2 * num_waypoints) - 1);
  EXPECT_GT(per_waypoint_managers, shared_managers);

  RecordProperty("waypoints", static_cast<int>(num_waypoints));
  RecordProperty("shared_contact_managers", static_cast<int>(shared_managers));
  RecordProperty("per_waypoint_contact_managers", static_cast<int>(per_waypoint_managers));
  std::cout << "waypoints: " << num_waypoints << ", contact managers shared: " << shared_managers
            << ", per waypoint: " << per_waypoint_managers << '\n';
}

TEST(DescartesJointLimitsStateEvaluator, RejectsStatesOutsideLimits)  // NOLINT
{
  Eigen::MatrixX2d limits(2, 2);
  limits << -1.0, 1.0, -2.0, 0.5;

  const DescartesJointLimitsStateEvaluatorD evaluator(limits);
  const auto evaluate = [&evaluator](double a, double b) {
    return evaluator.evaluate(descartes_light::State<double>(Eigen::Vector2d(a, b)));
  };

  // A state within or on the limits is valid and adds no cost
  EXPECT_EQ(evaluate(0.0, 0.0), std::make_pair(true, 0.0));
  EXPECT_EQ(evaluate(-1.0, -2.0), std::make_pair(true, 0.0));
  EXPECT_EQ(evaluate(1.0, 0.5), std::make_pair(true, 0.0));

  // Any joint past either limit makes the state invalid
  EXPECT_FALSE(evaluate(1.0 + 1e-9, 0.0).first);
  EXPECT_FALSE(evaluate(-1.0 - 1e-9, 0.0).first);
  EXPECT_FALSE(evaluate(0.0, 0.5 + 1e-9).first);
  EXPECT_FALSE(evaluate(0.0, -2.0 - 1e-9).first);

  const DescartesJointLimitsStateEvaluatorF evaluator_f(limits);
  EXPECT_EQ(evaluator_f.evaluate(descartes_light::State<float>(Eigen::Vector2f(1.0F, 0.5F))),
            std::make_pair(true, 0.0F));
  EXPECT_FALSE(evaluator_f.evaluate(descartes_light::State<float>(Eigen::Vector2f(1.1F, 0.0F))).first);
}

TEST(DescartesJointLimitsStateEvaluator, RejectsStateWithWrongJointCount)  // NOLINT
{
  // The solver calls evaluate inside an OpenMP loop, where an exception would terminate the process
  Eigen::MatrixX2d limits(2, 2);
  limits << -1.0, 1.0, -2.0, 0.5;
  const DescartesJointLimitsStateEvaluatorD evaluator(limits);
  EXPECT_EQ(evaluator.numJoints(), 2);

  std::pair<bool, double> result{ true, 0.0 };
  EXPECT_NO_THROW(result = evaluator.evaluate(descartes_light::State<double>(Eigen::Vector3d::Zero())));  // NOLINT
  EXPECT_EQ(result, std::make_pair(false, 0.0));
}

/** @brief The default move profile, with a joint limit state evaluator that checks one joint too few */
class ShortLimitsMoveProfile : public DescartesDefaultMoveProfileD
{
public:
  std::unique_ptr<descartes_light::StateEvaluator<double>>
  createStateEvaluator(const MoveInstructionPoly& /*move_instruction*/,
                       const tesseract::common::ManipulatorInfo& composite_manip_info,
                       const std::shared_ptr<const Environment>& env) const override
  {
    const Eigen::MatrixX2d limits = env->getJointGroup(composite_manip_info.manipulator)->getLimits().joint_limits;
    return std::make_unique<DescartesJointLimitsStateEvaluatorD>(limits.topRows(limits.rows() - 1));
  }
};

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerFailsOnStateEvaluatorJointCountMismatch)  // NOLINT
{
  // A joint limit evaluator sized for another manipulator fails the request before the solver runs
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", std::make_shared<ShortLimitsMoveProfile>());

  PlannerRequest request;
  request.instructions = createRasterProgram(manip, env_);
  request.env = env_;
  request.profiles = profiles;

  DescartesMotionPlannerD planner(DESCARTES_DEFAULT_NAMESPACE);
  const PlannerResponse response = planner.solve(request);
  EXPECT_FALSE(response.successful);
  EXPECT_NE(response.message.find("[0]"), std::string::npos) << response.message;
  EXPECT_NE(response.message.find("checks 5 joints"), std::string::npos) << response.message;
  EXPECT_NE(response.message.find("has 6"), std::string::npos) << response.message;
}

TEST_F(TesseractPlanningDescartesUnit, DescartesRobotSamplerReturnsEveryIKSolution)  // NOLINT
{
  // Without collision checking the sampler filters nothing: it returns exactly the kinematic group's IK solutions
  const Eigen::Isometry3d pose =
      Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, -.20, 0.8) * Eigen::Quaterniond(0, 0, -1.0, 0);
  auto kin_group = env_->getKinematicGroup(manip.manipulator, manip.manipulator_ik_solver);

  const DescartesRobotSamplerD sampler(manip.working_frame,
                                       pose,
                                       sampleFixed,
                                       kin_group,
                                       nullptr,
                                       manip.tcp_frame,
                                       Eigen::Isometry3d::Identity(),
                                       true,
                                       false);
  const std::vector<StateSample<double>> samples = sampler.sample();

  IKSolutions ik_solutions;
  kin_group->calcInvKin(ik_solutions,
                        KinGroupIKInputs{ KinGroupIKInput(pose, manip.working_frame, manip.tcp_frame) },
                        Eigen::VectorXd::Zero(static_cast<Eigen::Index>(kin_group->numJoints())));
  ASSERT_FALSE(ik_solutions.empty());
  ASSERT_EQ(samples.size(), ik_solutions.size());
  for (std::size_t i = 0; i < samples.size(); ++i)
  {
    EXPECT_TRUE(samples[i].state->values.isApprox(ik_solutions[i])) << "solution " << i;
    EXPECT_EQ(samples[i].cost, 0.0);
  }
}

TEST_F(TesseractPlanningDescartesUnit, DescartesDefaultMoveProfileStateEvaluatorChecksJointLimits)  // NOLINT
{
  auto kin_group = env_->getKinematicGroup(manip.manipulator, manip.manipulator_ik_solver);
  const Eigen::MatrixX2d limits = kin_group->getLimits().joint_limits;
  const Eigen::VectorXd inside = (limits.col(0) + limits.col(1)) / 2.0;
  Eigen::VectorXd outside = inside;
  outside(0) = limits(0, 1) + 0.1;

  const DescartesDefaultMoveProfileD profile;

  // A Cartesian waypoint's IK solutions are checked against the joint limits
  const CartesianWaypoint cartesian_wp{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(0.8, -.20, 0.8) *
                                        Eigen::Quaterniond(0, 0, -1.0, 0) };
  const MoveInstruction cartesian_move(cartesian_wp, MoveInstructionType::LINEAR, "TEST_PROFILE", manip);
  auto cartesian_evaluator = profile.createStateEvaluator(cartesian_move, manip, env_);
  EXPECT_EQ(cartesian_evaluator->evaluate(descartes_light::State<double>(inside)), std::make_pair(true, 0.0));
  EXPECT_FALSE(cartesian_evaluator->evaluate(descartes_light::State<double>(outside)).first);

  // A joint waypoint is taken as given, as it was before the joint limit check moved out of the sampler
  const JointWaypoint joint_wp{ kin_group->getJointIds(), inside, true };
  const MoveInstruction joint_move(joint_wp, MoveInstructionType::FREESPACE, "TEST_PROFILE", manip);
  auto joint_evaluator = profile.createStateEvaluator(joint_move, manip, env_);
  EXPECT_EQ(joint_evaluator->evaluate(descartes_light::State<double>(outside)), std::make_pair(true, 0.0));
}

/**
 * @brief Joint 4 lower or upper limit moved just past its 0 rad IK branch, inside the IK solver's limit tolerance
 * @details KinematicGroup keeps an IK solution within satisfiesLimits' default 1e-6 rad of a limit, so the 0 rad wrist
 * branch reaches the sampler and only the joint limit filter rejects it. 5e-7 rad is half that tolerance.
 */
static constexpr double WRIST_BAND_OFFSET = 5e-7;

/** @brief Joint 4 limit magnitude of the IRB2400 [rad] */
static constexpr double JOINT_4_LIMIT = 3.49;

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerStateEvaluatorRejectsWristBranchPastJointLimit)  // NOLINT
{
  // With joint 4 limited to [5e-7, 3.49] or [-3.49, -5e-7], the IK solver still returns the 0 rad wrist branch of every
  // raster pose. Only the state evaluator rejects it, so the plan must take the +-pi branch on the allowed side. The
  // planner clamps a solution within 1e-6 rad of a limit, which would hide a 0 rad state as 5e-7 rad: the branch check,
  // not the limit check, is what fails when the evaluator is bypassed. Target poses are fixed: a sampled tool z lets
  // the solver pick joint 6 among cost ties, and either wrist branch is then reachable.
  for (const bool lower_side : { true, false })
  {
    std::shared_ptr<Environment> env = env_->clone();
    if (lower_side)
      env->applyCommand(
          std::make_shared<ChangeJointPositionLimitsCommand>("joint_4", WRIST_BAND_OFFSET, JOINT_4_LIMIT));
    else
      env->applyCommand(
          std::make_shared<ChangeJointPositionLimitsCommand>("joint_4", -JOINT_4_LIMIT, -WRIST_BAND_OFFSET));
    const auto joint_group = env->getJointGroup(manip.manipulator);
    const std::vector<tesseract::common::JointId>& joint_ids = joint_group->getJointIds();
    const auto joint_4_it = std::find(joint_ids.begin(), joint_ids.end(), tesseract::common::JointId("joint_4"));
    ASSERT_NE(joint_4_it, joint_ids.end());
    const auto joint_4_index = static_cast<Eigen::Index>(std::distance(joint_ids.begin(), joint_4_it));
    const Eigen::MatrixX2d limits = joint_group->getLimits().joint_limits;
    // Exact check, unlike satisfiesLimits, which accepts values within an absolute and relative tolerance of a limit
    const DescartesJointLimitsStateEvaluatorD limits_evaluator(limits);

    for (const bool use_redundant_joint_solutions : { false, true })
    {
      for (const bool allow_collision : { false, true })
      {
        SCOPED_TRACE(::testing::Message() << "lower side " << lower_side << ", redundant "
                                          << use_redundant_joint_solutions << ", allow collision " << allow_collision);
        auto move_profile = std::make_shared<DescartesDefaultMoveProfileD>();
        move_profile->target_pose_fixed = true;
        move_profile->use_redundant_joint_solutions = use_redundant_joint_solutions;
        move_profile->allow_collision = allow_collision;
        move_profile->enable_edge_collision = true;
        move_profile->vertex_contact_manager_config = ContactManagerConfig{ 0.05 };
        auto solver_profile = std::make_shared<DescartesLadderGraphSolverProfileD>();
        solver_profile->num_threads = 1;

        auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
        profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
        profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

        PlannerRequest request;
        request.instructions = createRasterProgram(manip, env);
        request.env = env;
        request.profiles = profiles;

        DescartesMotionPlannerD planner(DESCARTES_DEFAULT_NAMESPACE);
        const PlannerResponse response = planner.solve(request);
        ASSERT_TRUE(response.successful) << response.message;

        const std::vector<Eigen::VectorXd> plan = getJointPositions(response.results);
        ASSERT_FALSE(plan.empty());
        for (std::size_t i = 0; i < plan.size(); ++i)
        {
          EXPECT_TRUE(limits_evaluator.evaluate(descartes_light::State<double>(plan[i])).first)
              << "waypoint " << i << ": " << plan[i].transpose();
          // The rejected branch is at 0 rad, the allowed one at +-pi: pi/2 separates them
          const double joint_4 = plan[i](joint_4_index);
          EXPECT_GT(lower_side ? joint_4 : -joint_4, M_PI_2) << "waypoint " << i << ": " << plan[i].transpose();
        }
      }
    }
  }
}

TEST_F(TesseractPlanningDescartesUnit, DescartesRedundantSolutionsKeepJointPastLimit)  // NOLINT
{
  // An IK solution within satisfiesLimits' tolerance past joint 4's limit is a valid KinematicGroup solution, and the
  // state evaluator rejects it. Its redundant siblings, which the sampler adds by moving redundancy capable joints by
  // 2 pi, must keep joint 4's value so the evaluator rejects them too. If the expansion clamps joint 4 onto its limit,
  // a sibling passes and the planner takes the rejected wrist branch. The solution is the upper side raster's middle
  // waypoint that the Linux and Intel macOS IK solvers returned, built directly so the case does not hinge on the
  // platform's floating point.
  std::shared_ptr<Environment> env = env_->clone();
  env->applyCommand(std::make_shared<ChangeJointPositionLimitsCommand>("joint_4", -JOINT_4_LIMIT, -WRIST_BAND_OFFSET));
  auto kin_group = env->getKinematicGroup(manip.manipulator, manip.manipulator_ik_solver);
  const std::vector<tesseract::common::JointId>& joint_ids = kin_group->getJointIds();
  const auto joint_4_it = std::find(joint_ids.begin(), joint_ids.end(), tesseract::common::JointId("joint_4"));
  ASSERT_NE(joint_4_it, joint_ids.end());
  const auto joint_4_index = static_cast<Eigen::Index>(std::distance(joint_ids.begin(), joint_4_it));
  const Eigen::MatrixX2d limits = kin_group->getLimits().joint_limits;

  Eigen::VectorXd sol(6);
  sol << 0.0, 0.094015065084858129, 0.68106036250493107, 0.0, 0.79572089921000444, 0.0;
  ASSERT_EQ(sol.size(), limits.rows());
  sol(joint_4_index) = limits(joint_4_index, 1) + WRIST_BAND_OFFSET;
  ASSERT_GT(sol(joint_4_index), limits(joint_4_index, 1));
  ASSERT_TRUE(tesseract::common::satisfiesLimits<double>(sol, limits));

  const DescartesJointLimitsStateEvaluatorD limits_evaluator(limits);
  EXPECT_FALSE(limits_evaluator.evaluate(descartes_light::State<double>(sol)).first);

  std::vector<Eigen::VectorXd> redundant_solutions;
  getRedundantSolutions<double>(redundant_solutions, sol, limits, kin_group->getRedundancyCapableJointIndices());
  ASSERT_FALSE(redundant_solutions.empty());
  for (std::size_t i = 0; i < redundant_solutions.size(); ++i)
  {
    const Eigen::VectorXd& redundant = redundant_solutions[i];
    EXPECT_EQ(redundant(joint_4_index), sol(joint_4_index)) << "sibling " << i << ": " << redundant.transpose();
    EXPECT_FALSE(limits_evaluator.evaluate(descartes_light::State<double>(redundant)).first)
        << "sibling " << i << ": " << redundant.transpose();
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
