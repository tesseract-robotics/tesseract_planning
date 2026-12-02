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
#include <gtest/gtest.h>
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

#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/utils.h>

#include <tesseract/motion_planners/descartes/descartes_collision_cache.h>
#include <tesseract/motion_planners/descartes/descartes_motion_planner.h>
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

  return generateInterpolatedProgram(program, env, 3.14, 1.0, 3.14, 10);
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

TEST_F(TesseractPlanningDescartesUnit, DescartesPlannerSharedCollisionMatchesPerWaypoint)  // NOLINT
{
  // Sharing the collision objects must not change the plan, also with several threads sampling at once
  auto solver_profile = std::make_shared<DescartesLadderGraphSolverProfileD>();
  solver_profile->num_threads = 4;

  auto shared_profile = std::make_shared<DescartesDefaultMoveProfileD>();
  configureCollisionProfile(*shared_profile);
  auto per_waypoint_profile = std::make_shared<PerWaypointCollisionMoveProfile>();
  configureCollisionProfile(*per_waypoint_profile);

  auto shared_profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  shared_profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", shared_profile);
  shared_profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);
  auto per_waypoint_profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  per_waypoint_profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", per_waypoint_profile);
  per_waypoint_profiles->addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  PlannerRequest request;
  request.instructions = createRasterProgram(manip, env_);
  request.env = env_;

  DescartesMotionPlannerD planner(DESCARTES_DEFAULT_NAMESPACE);
  request.profiles = per_waypoint_profiles;
  const PlannerResponse per_waypoint_response = planner.solve(request);
  ASSERT_TRUE(per_waypoint_response.successful) << per_waypoint_response.message;
  const std::vector<Eigen::VectorXd> expected = getJointPositions(per_waypoint_response.results);

  request.profiles = shared_profiles;
  for (int i = 0; i < 10; ++i)
  {
    const PlannerResponse shared_response = planner.solve(request);
    ASSERT_TRUE(shared_response.successful) << shared_response.message;
    const std::vector<Eigen::VectorXd> actual = getJointPositions(shared_response.results);
    ASSERT_EQ(actual.size(), expected.size());
    for (std::size_t j = 0; j < expected.size(); ++j)
      EXPECT_TRUE(actual[j].isApprox(expected[j], 1e-5)) << "waypoint " << j;
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
