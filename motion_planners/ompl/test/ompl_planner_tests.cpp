/**
 * @file ompl_planner_tests.cpp
 * @brief This contains unit test for the tesseract descartes planner
 *
 * @author Levi Armstrong, Jonathan Meyer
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
#include <ompl/geometric/planners/sbl/SBL.h>
#include <ompl/geometric/planners/est/EST.h>
#include <ompl/geometric/planners/kpiece/LBKPIECE1.h>
#include <ompl/geometric/planners/kpiece/BKPIECE1.h>
#include <ompl/geometric/planners/kpiece/KPIECE1.h>
#include <ompl/geometric/planners/rrt/RRT.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ompl/geometric/planners/rrt/TRRT.h>
#include <ompl/geometric/planners/prm/PRM.h>
#include <ompl/geometric/planners/prm/PRMstar.h>
#include <ompl/geometric/planners/prm/LazyPRMstar.h>
#include <ompl/geometric/planners/prm/SPARS.h>
#include <ompl/geometric/planners/informedtrees/BITstar.h>
#include <ompl/geometric/planners/informedtrees/AITstar.h>
#include <ompl/geometric/planners/informedtrees/EITstar.h>
#include <ompl/geometric/planners/informedtrees/EIRMstar.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/DiscreteMotionValidator.h>
#include <ompl/geometric/SimpleSetup.h>

#include <ompl/util/RandomNumbers.h>

#include <functional>
#include <cmath>
#include <gtest/gtest.h>
#include <tesseract/common/logging.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/types.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/serialization.h>
#include <tesseract/common/unit_test_utils.h>

#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/kinematic_group.h>

#include <tesseract/scene_graph/link.h>
#include <tesseract/scene_graph/joint.h>

#include <tesseract/environment/environment.h>
#include <tesseract/environment/utils.h>
#include <tesseract/environment/commands/add_link_command.h>

#include <tesseract/motion_planners/ompl/ompl_motion_planner.h>
#include <tesseract/motion_planners/ompl/ompl_planner_configurator.h>
#include <tesseract/motion_planners/ompl/cereal_serialization.h>
#include <tesseract/motion_planners/ompl/profile/ompl_real_vector_move_profile.h>
#include <tesseract/motion_planners/ompl/collision_cost_objective.h>
#include <tesseract/motion_planners/ompl/continuous_motion_validator.h>
#include <tesseract/motion_planners/ompl/discrete_motion_validator.h>
#include <tesseract/motion_planners/ompl/planner_validator_compatibility.h>
#include <tesseract/motion_planners/ompl/utils.h>

#include <tesseract/motion_planners/types.h>
#include <tesseract/motion_planners/utils.h>
#include <tesseract/motion_planners/simple/interpolation.h>

#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/utils.h>

#include <tesseract/common/resource_locator.h>

#include <tesseract/geometry/impl/box.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/state_solver/state_solver.h>

using namespace tesseract::scene_graph;
using namespace tesseract::collision;
using namespace tesseract::environment;
using namespace tesseract::geometry;
using namespace tesseract::kinematics;
using namespace tesseract::motion_planners;
using namespace tesseract::command_language;

const static int SEED = 1;
const static std::vector<double> start_state = { -0.5, 0.5, 0.0, -1.3348, 0.0, 1.4959, 0.0 };
const static std::vector<double> end_state = { 0.5, 0.5, 0.0, -1.3348, 0.0, 1.4959, 0.0 };
static const std::string OMPL_DEFAULT_NAMESPACE = "OMPLMotionPlannerTask";

static void addBox(tesseract::environment::Environment& env)
{
  Link link_1("box_attached");

  Visual::Ptr visual = std::make_shared<Visual>();
  visual->origin = Eigen::Isometry3d::Identity();
  visual->origin.translation() = Eigen::Vector3d(0.5, 0, 0.55);
  visual->geometry = std::make_shared<tesseract::geometry::Box>(0.4, 0.001, 0.4);
  link_1.visual.push_back(visual);

  Collision::Ptr collision = std::make_shared<Collision>();
  collision->origin = visual->origin;
  collision->geometry = visual->geometry;
  link_1.collision.push_back(collision);

  Joint joint_1("joint_n1");
  joint_1.parent_link_id = "base_link";
  joint_1.child_link_id = link_1.getId();
  joint_1.type = JointType::FIXED;

  env.applyCommand(std::make_shared<AddLinkCommand>(link_1, joint_1));
}

template <typename Configurator>
class OMPLTestFixture : public ::testing::Test
{
public:
  OMPLTestFixture() : configurator(std::make_shared<Configurator>()) {}
  using ::testing::Test::Test;
  std::shared_ptr<Configurator> configurator;
  OMPLMotionPlanner ompl_planner{ OMPL_DEFAULT_NAMESPACE };
};

using Implementations = ::testing::Types<SBLConfigurator,
                                         PRMConfigurator,
                                         PRMstarConfigurator,
                                         LazyPRMstarConfigurator,
                                         ESTConfigurator,
                                         BKPIECE1Configurator,
                                         KPIECE1Configurator,
                                         // LBKPIECE1Configurator,
                                         // RRTConfigurator,
                                         // RRTstarConfigurator,
                                         // SPARSConfigurator,
                                         // TRRTConfigurator,
                                         RRTConnectConfigurator,
                                         BITstarConfigurator,
                                         AITstarConfigurator>;
// EITstarConfigurator is not in this list: these tests check collision with LVS_CONTINUOUS, which EIT* cannot
// use (OMPL 1.7 EIT* never calls the motion validator, EITstar.cpp:1272-1279). See the OMPLEITstar tests below.

TYPED_TEST_CASE(OMPLTestFixture, Implementations);  // NOLINT

TYPED_TEST(OMPLTestFixture, OMPLFreespacePlannerUnit)  // NOLINT
{
  EXPECT_EQ(ompl::RNG::getSeed(), SEED) << "Randomization seed does not match expected: " << ompl::RNG::getSeed()
                                        << " vs. " << SEED;

  // Step 1: Load scene and srdf
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  Environment::Ptr env = std::make_shared<Environment>();
  std::filesystem::path urdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
  std::filesystem::path srdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
  EXPECT_TRUE(env->init(urdf_path, srdf_path, locator));

  tesseract::common::ManipulatorInfo manip;
  manip.manipulator = "manipulator";
  manip.working_frame = "base_link";
  manip.tcp_frame = "tool0";

  // Step 2: Add box to environment
  addBox(*env);

  // Step 3: Create ompl planner config and populate it
  auto joint_group = env->getJointGroup(manip.manipulator);

  // Specify a start waypoint
  JointWaypoint wp1{ joint_group->getJointIds(),
                     Eigen::Map<const Eigen::VectorXd>(start_state.data(), static_cast<long>(start_state.size())) };

  // Specify a end waypoint
  JointWaypoint wp2{ joint_group->getJointIds(),
                     Eigen::Map<const Eigen::VectorXd>(end_state.data(), static_cast<long>(end_state.size())) };

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE");
  MoveInstruction plan_f2(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Create a program
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);
  program.push_back(plan_f2);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto move_profile = std::make_shared<OMPLRealVectorMoveProfile>();
  move_profile->contact_manager_config.default_margin = 0.025;
  move_profile->collision_check_config.longest_valid_segment_length = 0.1;
  move_profile->collision_check_config.type = tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS;
  move_profile->solver_config.planning_time = 10;
  move_profile->solver_config.optimize = false;
  move_profile->solver_config.max_solutions = 2;
  move_profile->solver_config.simplify = false;
  move_profile->solver_config.planners = { this->configurator, this->configurator };

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(OMPL_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);

  // Create Planner Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env;
  request.profiles = profiles;

  // Create Planner and solve
  OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse planner_response = ompl_planner.solve(request);

  if (!planner_response)
  {
    TESSERACT_LOG_ERROR("CI Error: {}", planner_response.message.c_str());
  }

  EXPECT_TRUE(&planner_response);
  EXPECT_GE(planner_response.results.getMoveInstructionCount(), 21);  // 10 per segment + start a instruction
  EXPECT_GE(planner_response.results.size(), 21);
  EXPECT_TRUE(wp1.getPosition().isApprox(
      getJointPosition(planner_response.results.getFirstMoveInstruction()->getWaypoint()), 1e-5));

  for (const auto& i : planner_response.results)
  {
    const auto& mi = i.as<MoveInstructionPoly>();
    if (mi.getUUID() == plan_f1.getUUID())
    {
      EXPECT_TRUE(wp2.getPosition().isApprox(getJointPosition(mi.getWaypoint()), 1e-5));
      break;
    }
  }

  EXPECT_TRUE(wp1.getPosition().isApprox(
      getJointPosition(planner_response.results.getLastMoveInstruction()->getWaypoint()), 1e-5));

  // Check for start state in collision error
  std::vector<double> swp = { 0, 0.7, 0.0, 0, 0.0, 0, 0.0 };

  // Define New Start Instruction
  wp1.setPosition(Eigen::Map<const Eigen::VectorXd>(swp.data(), static_cast<long>(swp.size())));
  wp1.setJointIds(joint_group->getJointIds());

  start_instruction = MoveInstruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Create a new program
  program = CompositeInstruction();
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a new seed
  interpolated_program = generateInterpolatedProgram(program, env, 3.14, 1.0, 3.14, 10);

  // Update Configuration
  request.instructions = interpolated_program;
  request.data = nullptr;  // Note: Nust clear the saved problem or it will use it instead.

  // Solve
  planner_response = ompl_planner.solve(request);
  EXPECT_FALSE(planner_response);

  // Check for end state in collision error
  swp = start_state;
  std::vector<double> ewp = { 0, 0.7, 0.0, 0, 0.0, 0, 0.0 };

  wp1.setPosition(Eigen::Map<const Eigen::VectorXd>(swp.data(), static_cast<long>(swp.size())));
  wp1.setJointIds(joint_group->getJointIds());

  wp2.setPosition(Eigen::Map<const Eigen::VectorXd>(ewp.data(), static_cast<long>(ewp.size())));
  wp2.setJointIds(joint_group->getJointIds());

  // Define Start Instruction
  start_instruction = MoveInstruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Define Plan Instructions
  plan_f1 = MoveInstruction(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Create a new program
  program = CompositeInstruction();
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a new seed
  interpolated_program = generateInterpolatedProgram(program, env, 3.14, 1.0, 3.14, 10);

  // Update Configuration
  request.instructions = interpolated_program;
  request.data = nullptr;  // Note: Nust clear the saved problem or it will use it instead.

  // Set new configuration and solve
  planner_response = ompl_planner.solve(request);
  EXPECT_FALSE(planner_response);
}

TYPED_TEST(OMPLTestFixture, OMPLFreespaceCartesianGoalPlannerUnit)  // NOLINT
{
  EXPECT_EQ(ompl::RNG::getSeed(), SEED) << "Randomization seed does not match expected: " << ompl::RNG::getSeed()
                                        << " vs. " << SEED;

  // Step 1: Load scene and srdf
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  Environment::Ptr env = std::make_shared<Environment>();
  std::filesystem::path urdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
  std::filesystem::path srdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
  EXPECT_TRUE(env->init(urdf_path, srdf_path, locator));

  // Set manipulator
  tesseract::common::ManipulatorInfo manip;
  manip.tcp_frame = "tool0";
  manip.manipulator = "manipulator";
  manip.working_frame = "base_link";

  // Step 2: Add box to environment
  addBox(*(env));

  // Step 3: Create ompl planner config and populate it
  auto kin_group = env->getKinematicGroup(manip.manipulator);

  // Specify a start waypoint
  JointWaypoint wp1{ kin_group->getJointIds(),
                     Eigen::Map<const Eigen::VectorXd>(start_state.data(), static_cast<long>(start_state.size())) };

  // Specify a end waypoint
  auto goal_jv = Eigen::Map<const Eigen::VectorXd>(end_state.data(), static_cast<long>(end_state.size()));
  Eigen::Isometry3d goal = kin_group->calcFwdKin(goal_jv).at(manip.tcp_frame);
  CartesianWaypoint wp2{ goal };

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Create a program
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto move_profile = std::make_shared<OMPLRealVectorMoveProfile>();
  move_profile->contact_manager_config.default_margin = 0.02;
  move_profile->collision_check_config.longest_valid_segment_length = 0.1;
  move_profile->collision_check_config.type = tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS;
  move_profile->solver_config.planning_time = 10;
  move_profile->solver_config.optimize = false;
  move_profile->solver_config.max_solutions = 2;
  move_profile->solver_config.simplify = false;
  move_profile->solver_config.planners = { this->configurator, this->configurator };

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(OMPL_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);

  // Create Planner Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env;
  request.profiles = profiles;

  // Create Planner and solve
  OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse planner_response = ompl_planner.solve(request);

  if (!planner_response)
  {
    TESSERACT_LOG_ERROR("CI Error: {}", planner_response.message.c_str());
  }
  EXPECT_TRUE(&planner_response);
  EXPECT_GE(planner_response.results.getMoveInstructionCount(), 10);
  EXPECT_TRUE(wp1.getPosition().isApprox(
      getJointPosition(planner_response.results.getFirstMoveInstruction()->getWaypoint()), 1e-5));

  Eigen::Isometry3d check_goal =
      kin_group->calcFwdKin(getJointPosition(planner_response.results.getLastMoveInstruction()->getWaypoint()))
          .at(manip.tcp_frame);
  EXPECT_TRUE(wp2.getTransform().isApprox(check_goal, 1e-3));
}

TYPED_TEST(OMPLTestFixture, OMPLFreespaceCartesianStartPlannerUnit)  // NOLINT
{
  EXPECT_EQ(ompl::RNG::getSeed(), SEED) << "Randomization seed does not match expected: " << ompl::RNG::getSeed()
                                        << " vs. " << SEED;

  // Step 1: Load scene and srdf
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  Environment::Ptr env = std::make_shared<Environment>();
  std::filesystem::path urdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
  std::filesystem::path srdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
  EXPECT_TRUE(env->init(urdf_path, srdf_path, locator));

  // Set manipulator
  tesseract::common::ManipulatorInfo manip;
  manip.tcp_frame = "tool0";
  manip.manipulator = "manipulator";
  manip.working_frame = "base_link";

  // Step 2: Add box to environment
  addBox(*(env));

  // Step 3: Create ompl planner config and populate it
  auto kin_group = env->getKinematicGroup(manip.manipulator);

  // Specify a start waypoint
  auto start_jv = Eigen::Map<const Eigen::VectorXd>(start_state.data(), static_cast<long>(start_state.size()));
  Eigen::Isometry3d start = kin_group->calcFwdKin(start_jv).at(manip.tcp_frame);
  CartesianWaypoint wp1{ start };

  // Specify a end waypoint
  JointWaypoint wp2{ kin_group->getJointIds(),
                     Eigen::Map<const Eigen::VectorXd>(end_state.data(), static_cast<long>(end_state.size())) };

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Create a program
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto move_profile = std::make_shared<OMPLRealVectorMoveProfile>();
  move_profile->contact_manager_config.default_margin = 0.02;
  move_profile->collision_check_config.longest_valid_segment_length = 0.1;
  move_profile->collision_check_config.type = tesseract::collision::CollisionEvaluatorType::CONTINUOUS;
  move_profile->solver_config.planning_time = 10;
  move_profile->solver_config.optimize = false;
  move_profile->solver_config.max_solutions = 2;
  move_profile->solver_config.simplify = false;
  move_profile->solver_config.planners = { this->configurator, this->configurator };

  // Serialization
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile, OMPLRealVectorMoveProfile>(move_profile,
                                                                                                          "ompl_move_"
                                                                                                          "profile");

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(OMPL_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);

  // Create Planner Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env;
  request.profiles = profiles;

  // Create Planner and solve
  OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse planner_response = ompl_planner.solve(request);

  if (!planner_response)
  {
    TESSERACT_LOG_ERROR("CI Error: {}", planner_response.message.c_str());
  }

  EXPECT_TRUE(&planner_response);
  EXPECT_GE(planner_response.results.getMoveInstructionCount(), 11);
  EXPECT_TRUE(wp2.getPosition().isApprox(
      getJointPosition(planner_response.results.getLastMoveInstruction()->getWaypoint()), 1e-5));

  Eigen::Isometry3d check_start =
      kin_group->calcFwdKin(getJointPosition(planner_response.results.getFirstMoveInstruction()->getWaypoint()))
          .at(manip.tcp_frame);
  EXPECT_TRUE(wp1.getTransform().isApprox(check_start, 1e-3));
}

// TEST(OMPLMultiPlanner, OMPLMultiPlannerUnit)  // NOLINT
//{
//  EXPECT_EQ(ompl::RNG::getSeed(), SEED) << "Randomization seed does not match expected: " << ompl::RNG::getSeed()
//                                        << " vs. " << SEED;

//  // Step 1: Load scene and srdf
//  tesseract::scene_graph::ResourceLocator::Ptr locator =
//      std::make_shared<tesseract::scene_graph::SimpleResourceLocator>(locateResource);
//  Tesseract::Ptr tesseract = std::make_shared<Tesseract>();
//  std::filesystem::path urdf_path(std::string(TESSERACT_SUPPORT_DIR) + "/urdf/lbr_iiwa_14_r820.urdf");
//  std::filesystem::path srdf_path(std::string(TESSERACT_SUPPORT_DIR) + "/urdf/lbr_iiwa_14_r820.srdf");
//  EXPECT_TRUE(tesseract->init(urdf_path, srdf_path, locator));

//  // Step 2: Add box to environment
//  addBox(*(env));

//  // Step 3: Create ompl planner config and populate it
//  auto kin = env->getManipulatorManager()->getFwdKinematicSolver(manip.manipulator);
//  std::vector<double> swp = start_state;
//  std::vector<double> ewp = end_state;

//  OMPLMotionPlanner ompl_planner;

//  std::vector<OMPLPlannerConfigurator::ConstPtr> planners = { std::make_shared<SBLConfigurator>(),
//                                                              std::make_shared<RRTConnectConfigurator>() };
//  auto ompl_config = std::make_shared<OMPLPlannerFreespaceConfig>(tesseract, manip.manipulator, planners);

//  ompl_config->start_waypoint = std::make_shared<tesseract_motion_planners::JointWaypoint>(swp,
//  kin->getJointNames()); ompl_config->end_waypoint = std::make_shared<tesseract_motion_planners::JointWaypoint>(ewp,
//  kin->getJointNames()); ompl_config->collision_safety_margin = 0.02; ompl_config->planning_time = 5.0;
//  ompl_config->max_solutions = 2;
//  ompl_config->longest_valid_segment_fraction = 0.01;

//  ompl_config->collision_continuous = true;
//  ompl_config->collision_check = true;
//  ompl_config->simplify = false;
//  ompl_config->n_output_states = 50;

//  // Set the planner configuration
//  ompl_planner.setConfiguration(ompl_config);

//  tesseract_motion_planners::PlannerResponse ompl_planning_response = ompl_planner.solve(ompl_planning_request);

//  if (!status)
//  {
//    TESSERACT_LOG_ERROR("CI Error: {}", status.message().c_str());
//  }
//  EXPECT_TRUE(&status);
//  EXPECT_EQ(ompl_planning_response.joint_trajectory.trajectory.rows(), ompl_config->n_output_states);

//  // Check for start state in collision error
//  swp = { 0, 0.7, 0.0, 0, 0.0, 0, 0.0 };
//  ompl_config->start_waypoint = std::make_shared<tesseract_motion_planners::JointWaypoint>(swp,
//  kin->getJointNames());

//  ompl_planner.setConfiguration(ompl_config);
//  status = ompl_planner.solve(ompl_planning_response);

//  EXPECT_FALSE(status);

//  // Check for start state in collision error
//  swp = start_state;
//  ewp = { 0, 0.7, 0.0, 0, 0.0, 0, 0.0 };
//  ompl_config->start_waypoint = std::make_shared<tesseract_motion_planners::JointWaypoint>(swp,
//  kin->getJointNames()); ompl_config->end_waypoint = std::make_shared<tesseract_motion_planners::JointWaypoint>(ewp,
//  kin->getJointNames());

//  ompl_planner.setConfiguration(ompl_config);
//  status = ompl_planner.solve(ompl_planning_response);

//  EXPECT_FALSE(status);

//  // Reset start and end waypoints
//  swp = start_state;
//  ewp = end_state;
//  ompl_config->start_waypoint = std::make_shared<tesseract_motion_planners::JointWaypoint>(swp,
//  kin->getJointNames()); ompl_config->end_waypoint = std::make_shared<tesseract_motion_planners::JointWaypoint>(ewp,
//  kin->getJointNames());
//}

namespace
{
class AlwaysInvalidStateValidator : public ompl::base::StateValidityChecker
{
public:
  using ompl::base::StateValidityChecker::StateValidityChecker;
  bool isValid(const ompl::base::State* /*state*/) const override { return false; }
};
}  // namespace

TEST(ContinuousMotionValidatorTest, StateValidatorBreakAtFirstInvalidState)  // NOLINT
{
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  auto env = std::make_shared<Environment>();
  std::filesystem::path urdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
  std::filesystem::path srdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
  ASSERT_TRUE(env->init(urdf_path, srdf_path, locator));

  auto joint_group = env->getJointGroup("manipulator");
  const auto dof = static_cast<unsigned>(joint_group->numJoints());
  const std::vector<tesseract::common::JointId> joint_ids = joint_group->getJointIds();
  const Eigen::MatrixX2d limits = joint_group->getLimits().joint_limits;

  auto rss = std::make_shared<ompl::base::RealVectorStateSpace>();
  for (unsigned i = 0; i < dof; ++i)
    rss->addDimension(joint_ids[i].name(), limits(i, 0), limits(i, 1));

  auto si = std::make_shared<ompl::base::SpaceInformation>(rss);
  si->setup();

  OMPLStateExtractor extractor = [dof](const ompl::base::State* state) -> Eigen::Map<Eigen::VectorXd> {
    return RealVectorStateSpaceExtractor(state, dof);
  };

  auto state_validator = std::make_shared<AlwaysInvalidStateValidator>(si);
  tesseract::collision::ContactManagerConfig contact_config;
  ContinuousMotionValidator validator(si, state_validator, *env, joint_group, contact_config, extractor);

  ompl::base::ScopedState<ompl::base::RealVectorStateSpace> s1(rss), s2(rss);
  for (unsigned i = 0; i < dof; ++i)
  {
    s1->values[i] = start_state[i];
    s2->values[i] = end_state[i];
  }

  const unsigned n_steps = rss->validSegmentCount(s1.get(), s2.get());
  ASSERT_GT(n_steps, 1U) << "Need multiple segments to exercise break behavior";

  ompl::base::ScopedState<ompl::base::RealVectorStateSpace> last_valid_state(rss);
  std::pair<ompl::base::State*, double> last_valid = std::make_pair(last_valid_state.get(), 0.0);

  EXPECT_FALSE(validator.checkMotion(s1.get(), s2.get(), last_valid));

  // With break, the loop stops at i=1 (first invalid segment): lastValid.second = 0/n_steps = 0.
  // Without break, subsequent invalid segments overwrite lastValid.second, ending at (n_steps-2)/n_steps.
  EXPECT_DOUBLE_EQ(last_valid.second, 0.0);
}

TEST(CollisionCostObjectiveTest, StateCostIsPenetrationDepth)  // NOLINT
{
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  auto env = std::make_shared<Environment>();
  std::filesystem::path urdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
  std::filesystem::path srdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
  ASSERT_TRUE(env->init(urdf_path, srdf_path, locator));
  addBox(*env);

  auto joint_group = env->getJointGroup("manipulator");
  const auto dof = static_cast<unsigned>(joint_group->numJoints());
  const std::vector<tesseract::common::JointId> joint_ids = joint_group->getJointIds();
  const Eigen::MatrixX2d limits = joint_group->getLimits().joint_limits;

  auto rss = std::make_shared<ompl::base::RealVectorStateSpace>();
  for (unsigned i = 0; i < dof; ++i)
    rss->addDimension(joint_ids[i].name(), limits(i, 0), limits(i, 1));

  auto si = std::make_shared<ompl::base::SpaceInformation>(rss);
  si->setup();

  OMPLStateExtractor extractor = [dof](const ompl::base::State* state) -> Eigen::Map<Eigen::VectorXd> {
    return RealVectorStateSpaceExtractor(state, dof);
  };

  tesseract::collision::ContactManagerConfig contact_config;
  const CollisionCostObjective objective(si, *env, joint_group, contact_config, extractor);

  ompl::base::ScopedState<ompl::base::RealVectorStateSpace> state(rss);
  for (unsigned i = 0; i < dof; ++i)
    state->values[i] = start_state[i];

  EXPECT_DOUBLE_EQ(objective.stateCost(state.get()).value(), 0.0);

  // The box spans the plane the arm sweeps through, so squaring up to it penetrates
  state->values[0] = 0.0;
  EXPECT_GT(objective.stateCost(state.get()).value(), 0.0);
}

namespace
{
/** @brief Joint count of the bare state space used to construct planners in the configurator tests */
const unsigned INFORMED_TEST_DOF = 7;

/** @brief Joint bound (rad) of that state space; any finite bounds let OMPL set up the space */
const double INFORMED_TEST_JOINT_BOUND = 3.14;

ompl::base::SpaceInformationPtr createBareSpaceInformation()
{
  auto rss = std::make_shared<ompl::base::RealVectorStateSpace>(INFORMED_TEST_DOF);
  rss->setBounds(-INFORMED_TEST_JOINT_BOUND, INFORMED_TEST_JOINT_BOUND);
  auto si = std::make_shared<ompl::base::SpaceInformation>(rss);
  si->setStateValidityChecker([](const ompl::base::State* /*state*/) { return true; });
  si->setup();
  return si;
}

/** @brief Every field a configurator sets must reach the planner, and its defaults must equal OMPL's own */
void expectPlannerMatches(const BITstarConfigurator& configurator, const ompl::geometric::BITstar& planner)
{
  EXPECT_DOUBLE_EQ(planner.getRewireFactor(), configurator.rewire_factor);
  EXPECT_EQ(planner.getAverageNumOfAllowedFailedAttemptsWhenSampling(),
            configurator.average_num_of_allowed_failed_attempts_when_sampling);
  EXPECT_EQ(planner.getSamplesPerBatch(), configurator.samples_per_batch);
  EXPECT_EQ(planner.getUseKNearest(), configurator.use_k_nearest);
  EXPECT_EQ(planner.getPruning(), configurator.pruning);
  EXPECT_DOUBLE_EQ(planner.getPruneThresholdFraction(), configurator.prune_threshold_fraction);
  EXPECT_EQ(planner.getJustInTimeSampling(), configurator.just_in_time_sampling);
  EXPECT_EQ(planner.getDropSamplesOnPrune(), configurator.drop_samples_on_prune);
  EXPECT_EQ(planner.getStopOnSolnImprovement(), configurator.stop_on_soln_improvement);
  EXPECT_EQ(planner.getConsiderApproximateSolutions(), configurator.consider_approximate_solutions);
}

void expectPlannerMatches(const AITstarConfigurator& configurator, const ompl::geometric::AITstar& planner)
{
  EXPECT_EQ(planner.getBatchSize(), configurator.batch_size);
  EXPECT_DOUBLE_EQ(planner.getRewireFactor(), configurator.rewire_factor);
  EXPECT_EQ(planner.areApproximateSolutionsTracked(), configurator.track_approximate_solutions);
  EXPECT_EQ(planner.isPruningEnabled(), configurator.enable_pruning);
  EXPECT_EQ(planner.getUseKNearest(), configurator.use_k_nearest);
  EXPECT_EQ(planner.getMaxNumberOfGoals(), configurator.max_number_of_goals);
}

// EITstar has no getters for initial_number_of_sparse_collision_checks and suboptimality_factor (EITstar.h:125,134)
void expectPlannerMatches(const EITstarConfigurator& configurator, const ompl::geometric::EITstar& planner)
{
  EXPECT_EQ(planner.getBatchSize(), configurator.batch_size);
  EXPECT_DOUBLE_EQ(planner.getRadiusFactor(), configurator.radius_factor);
  EXPECT_EQ(planner.isPruningEnabled(), configurator.enable_pruning);
  EXPECT_EQ(planner.areApproximateSolutionsTracked(), configurator.track_approximate_solutions);
  EXPECT_EQ(planner.getUseKNearest(), configurator.use_k_nearest);
  EXPECT_EQ(planner.getMaxNumberOfGoals(), configurator.max_number_of_goals);
}

void expectConfiguratorsEqual(const BITstarConfigurator& lhs, const BITstarConfigurator& rhs)
{
  EXPECT_DOUBLE_EQ(lhs.rewire_factor, rhs.rewire_factor);
  EXPECT_EQ(lhs.average_num_of_allowed_failed_attempts_when_sampling,
            rhs.average_num_of_allowed_failed_attempts_when_sampling);
  EXPECT_EQ(lhs.samples_per_batch, rhs.samples_per_batch);
  EXPECT_EQ(lhs.use_k_nearest, rhs.use_k_nearest);
  EXPECT_EQ(lhs.pruning, rhs.pruning);
  EXPECT_DOUBLE_EQ(lhs.prune_threshold_fraction, rhs.prune_threshold_fraction);
  EXPECT_EQ(lhs.just_in_time_sampling, rhs.just_in_time_sampling);
  EXPECT_EQ(lhs.drop_samples_on_prune, rhs.drop_samples_on_prune);
  EXPECT_EQ(lhs.stop_on_soln_improvement, rhs.stop_on_soln_improvement);
  EXPECT_EQ(lhs.consider_approximate_solutions, rhs.consider_approximate_solutions);
}

void expectConfiguratorsEqual(const AITstarConfigurator& lhs, const AITstarConfigurator& rhs)
{
  EXPECT_EQ(lhs.batch_size, rhs.batch_size);
  EXPECT_DOUBLE_EQ(lhs.rewire_factor, rhs.rewire_factor);
  EXPECT_EQ(lhs.track_approximate_solutions, rhs.track_approximate_solutions);
  EXPECT_EQ(lhs.enable_pruning, rhs.enable_pruning);
  EXPECT_EQ(lhs.use_k_nearest, rhs.use_k_nearest);
  EXPECT_EQ(lhs.max_number_of_goals, rhs.max_number_of_goals);
}

void expectConfiguratorsEqual(const EITstarConfigurator& lhs, const EITstarConfigurator& rhs)
{
  EXPECT_EQ(lhs.batch_size, rhs.batch_size);
  EXPECT_EQ(lhs.initial_number_of_sparse_collision_checks, rhs.initial_number_of_sparse_collision_checks);
  EXPECT_DOUBLE_EQ(lhs.radius_factor, rhs.radius_factor);
  EXPECT_DOUBLE_EQ(lhs.suboptimality_factor, rhs.suboptimality_factor);
  EXPECT_EQ(lhs.enable_pruning, rhs.enable_pruning);
  EXPECT_EQ(lhs.track_approximate_solutions, rhs.track_approximate_solutions);
  EXPECT_EQ(lhs.use_k_nearest, rhs.use_k_nearest);
  EXPECT_EQ(lhs.max_number_of_goals, rhs.max_number_of_goals);
}

/** @brief Round-trip a configurator through the polymorphic base pointer in every cereal archive format */
template <typename Configurator>
void expectCerealRoundTrip(const Configurator& configurator)
{
  const std::shared_ptr<const OMPLPlannerConfigurator> base = std::make_shared<Configurator>(configurator);
  using Serialization = tesseract::common::Serialization;
  using Archived = std::shared_ptr<const OMPLPlannerConfigurator>;

  const std::vector<Archived> decoded{
    Serialization::fromArchiveStringXML<Archived>(Serialization::toArchiveStringXML<Archived>(base)),
    Serialization::fromArchiveStringJSON<Archived>(Serialization::toArchiveStringJSON<Archived>(base)),
    Serialization::fromArchiveBinaryData<Archived>(Serialization::toArchiveBinaryData<Archived>(base)),
  };
  for (const auto& d : decoded)
  {
    auto derived = std::dynamic_pointer_cast<const Configurator>(d);
    ASSERT_TRUE(derived != nullptr);
    EXPECT_EQ(derived->getType(), configurator.getType());
    expectConfiguratorsEqual(*derived, configurator);
  }
}
}  // namespace

TEST(OMPLInformedPlannerConfigurators, DefaultsMatchOMPL)  // NOLINT
{
  auto si = createBareSpaceInformation();
  {
    BITstarConfigurator configurator;
    auto planner = std::dynamic_pointer_cast<ompl::geometric::BITstar>(configurator.create(si));
    ASSERT_TRUE(planner != nullptr);
    expectPlannerMatches(configurator, *planner);
    expectPlannerMatches(configurator, ompl::geometric::BITstar(si));
  }
  {
    AITstarConfigurator configurator;
    auto planner = std::dynamic_pointer_cast<ompl::geometric::AITstar>(configurator.create(si));
    ASSERT_TRUE(planner != nullptr);
    expectPlannerMatches(configurator, *planner);
    expectPlannerMatches(configurator, ompl::geometric::AITstar(si));
  }
  {
    EITstarConfigurator configurator;
    auto planner = std::dynamic_pointer_cast<ompl::geometric::EITstar>(configurator.create(si));
    ASSERT_TRUE(planner != nullptr);
    expectPlannerMatches(configurator, *planner);
    expectPlannerMatches(configurator, ompl::geometric::EITstar(si));
  }
}

TEST(OMPLInformedPlannerConfigurators, CreateAppliesEveryField)  // NOLINT
{
  auto si = createBareSpaceInformation();
  {
    BITstarConfigurator configurator;
    configurator.rewire_factor = 1.5;
    configurator.average_num_of_allowed_failed_attempts_when_sampling = 7;
    configurator.samples_per_batch = 250;
    configurator.use_k_nearest = false;
    configurator.pruning = false;
    configurator.prune_threshold_fraction = 0.2;
    configurator.just_in_time_sampling = true;
    configurator.drop_samples_on_prune = true;
    configurator.stop_on_soln_improvement = true;
    configurator.consider_approximate_solutions = true;
    auto planner = std::dynamic_pointer_cast<ompl::geometric::BITstar>(configurator.create(si));
    ASSERT_TRUE(planner != nullptr);
    expectPlannerMatches(configurator, *planner);
    EXPECT_EQ(configurator.getType(), OMPLPlannerType::BITstar);
    EXPECT_EQ(static_cast<int>(OMPLPlannerType::BITstar), 14);
  }
  {
    AITstarConfigurator configurator;
    configurator.batch_size = 250;
    configurator.rewire_factor = 1.5;
    configurator.track_approximate_solutions = false;
    configurator.enable_pruning = false;
    configurator.use_k_nearest = false;
    configurator.max_number_of_goals = 3;
    auto planner = std::dynamic_pointer_cast<ompl::geometric::AITstar>(configurator.create(si));
    ASSERT_TRUE(planner != nullptr);
    expectPlannerMatches(configurator, *planner);
    EXPECT_EQ(configurator.getType(), OMPLPlannerType::AITstar);
    EXPECT_EQ(static_cast<int>(OMPLPlannerType::AITstar), 15);
  }
  {
    EITstarConfigurator configurator;
    configurator.batch_size = 250;
    configurator.radius_factor = 1.5;
    configurator.enable_pruning = false;
    configurator.track_approximate_solutions = false;
    configurator.use_k_nearest = false;
    configurator.max_number_of_goals = 3;
    auto planner = std::dynamic_pointer_cast<ompl::geometric::EITstar>(configurator.create(si));
    ASSERT_TRUE(planner != nullptr);
    expectPlannerMatches(configurator, *planner);
    EXPECT_EQ(configurator.getType(), OMPLPlannerType::EITstar);
    EXPECT_EQ(static_cast<int>(OMPLPlannerType::EITstar), 16);
  }
}

TEST(OMPLInformedPlannerConfigurators, CerealRoundTrip)  // NOLINT
{
  expectCerealRoundTrip(BITstarConfigurator());
  expectCerealRoundTrip(AITstarConfigurator());
  expectCerealRoundTrip(EITstarConfigurator());  // infinite default suboptimality_factor

  BITstarConfigurator bit;
  bit.rewire_factor = 1.5;
  bit.average_num_of_allowed_failed_attempts_when_sampling = 7;
  bit.samples_per_batch = 250;
  bit.use_k_nearest = false;
  bit.pruning = false;
  bit.prune_threshold_fraction = 0.2;
  bit.just_in_time_sampling = true;
  bit.drop_samples_on_prune = true;
  bit.stop_on_soln_improvement = true;
  bit.consider_approximate_solutions = true;
  expectCerealRoundTrip(bit);

  AITstarConfigurator ait;
  ait.batch_size = 250;
  ait.rewire_factor = 1.5;
  ait.track_approximate_solutions = false;
  ait.enable_pruning = false;
  ait.use_k_nearest = false;
  ait.max_number_of_goals = 3;
  expectCerealRoundTrip(ait);

  EITstarConfigurator eit;
  eit.batch_size = 250;
  eit.initial_number_of_sparse_collision_checks = 4;
  eit.radius_factor = 1.5;
  eit.suboptimality_factor = 2.5;
  eit.enable_pruning = false;
  eit.track_approximate_solutions = false;
  eit.use_k_nearest = false;
  eit.max_number_of_goals = 3;
  expectCerealRoundTrip(eit);
}

namespace
{
/** @brief Planning time (s) for the EIT* tests; the same budget the typed planner tests above use */
const double EIT_PLANNING_TIME_S = 10;

/** @brief Contact margin (m) of the typed planner tests above */
const double EIT_CONTACT_MARGIN_M = 0.025;

/** @brief Longest valid segment (rad): a length in the joint-space L2 metric of the RealVectorStateSpace, which is
 * rad for this all-revolute arm (processLongestValidSegment divides it by the space's maximum extent). 0.1 is the
 * value of the typed planner tests above */
const double EIT_LONGEST_VALID_SEGMENT_RAD = 0.1;

/** @brief Segment length (rad, joint-space L2 as above) of the independent trajectory check: the
 * CollisionCheckConfig default, 20x finer than the planner's EIT_LONGEST_VALID_SEGMENT_RAD */
const double ORACLE_LONGEST_VALID_SEGMENT_RAD = 0.005;

/** @brief Margin (m) of the independent check: penetration only. LVS_DISCRETE checks states 0.1 rad apart, so a
 * valid plan may enter the 0.025 m planning margin between them (seen for EIT* and AIT* alike); it must not
 * penetrate */
const double ORACLE_CONTACT_MARGIN_M = 0.0;

/** @brief Joint state (rad) in collision with the box: the "start/end state in collision" state of the typed planner
 * tests above */
const std::vector<double> COLLIDING_STATE = { 0, 0.7, 0.0, 0, 0.0, 0, 0.0 };

struct EITstarProblem
{
  Environment::Ptr env;
  PlannerRequest request;
  std::vector<tesseract::common::JointId> joint_ids;
  std::shared_ptr<OMPLRealVectorMoveProfile> move_profile;
};

CompositeInstruction createEITstarProgram(const EITstarProblem& problem,
                                          const std::vector<double>& start,
                                          const std::vector<double>& end)
{
  tesseract::common::ManipulatorInfo manip;
  manip.manipulator = "manipulator";
  manip.working_frame = "base_link";
  manip.tcp_frame = "tool0";
  JointWaypoint wp1{ problem.joint_ids,
                     Eigen::Map<const Eigen::VectorXd>(start.data(), static_cast<long>(start.size())) };
  JointWaypoint wp2{ problem.joint_ids, Eigen::Map<const Eigen::VectorXd>(end.data(), static_cast<long>(end.size())) };
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(MoveInstruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE"));
  program.push_back(MoveInstruction(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE"));
  return generateInterpolatedProgram(program, problem.env, 3.14, 1.0, 3.14, 10);
}

/**
 * @brief The typed planner tests' problem with EIT* as the only planner
 * @param move_profile The profile to configure; a test passes a subclass to exercise an override
 */
EITstarProblem createEITstarProblem(
    tesseract::collision::CollisionEvaluatorType collision_type,
    const std::shared_ptr<OMPLRealVectorMoveProfile>& move_profile = std::make_shared<OMPLRealVectorMoveProfile>())
{
  EITstarProblem problem;
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  problem.env = std::make_shared<Environment>();
  std::filesystem::path urdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
  std::filesystem::path srdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
  EXPECT_TRUE(problem.env->init(urdf_path, srdf_path, locator));
  addBox(*problem.env);
  problem.joint_ids = problem.env->getJointGroup("manipulator")->getJointIds();

  move_profile->contact_manager_config.default_margin = EIT_CONTACT_MARGIN_M;
  move_profile->collision_check_config.longest_valid_segment_length = EIT_LONGEST_VALID_SEGMENT_RAD;
  move_profile->collision_check_config.type = collision_type;
  move_profile->solver_config.planning_time = EIT_PLANNING_TIME_S;
  move_profile->solver_config.optimize = false;
  move_profile->solver_config.simplify = false;
  move_profile->solver_config.planners = { std::make_shared<EITstarConfigurator>() };
  problem.move_profile = move_profile;

  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(OMPL_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);

  problem.request.instructions = createEITstarProgram(problem, start_state, end_state);
  problem.request.env = problem.env;
  problem.request.profiles = profiles;
  return problem;
}

/** @brief Reports RRTConnect as its type but builds Planner (EIT* or EIRM*): a configurator the type enum misjudges */
template <typename Planner>
struct MislabelledConfigurator : public RRTConnectConfigurator
{
  ompl::base::PlannerPtr create(ompl::base::SpaceInformationPtr si) const override
  {
    return std::make_shared<Planner>(si);
  }
};

/** @brief Its solver_config member lists RRTConnect, but the solver config it hands the planner runs EIT* */
class EITstarSolverConfigProfile : public OMPLRealVectorMoveProfile
{
public:
  std::unique_ptr<OMPLSolverConfig> createSolverConfig() const override
  {
    auto config = OMPLRealVectorMoveProfile::createSolverConfig();
    config->planners = { std::make_shared<EITstarConfigurator>() };
    return config;
  }
};

/** @brief A discrete motion validator plus an edge constraint (here: reject every motion) that a per-state check
 * cannot express */
class EdgeConstrainedMotionValidator : public DiscreteMotionValidator
{
public:
  using DiscreteMotionValidator::DiscreteMotionValidator;

  bool checkMotion(const ompl::base::State* /*s1*/, const ompl::base::State* /*s2*/) const override { return false; }

  bool checkMotion(const ompl::base::State* /*s1*/,
                   const ompl::base::State* /*s2*/,
                   std::pair<ompl::base::State*, double>& /*lastValid*/) const override
  {
    return false;
  }
};

/** @brief Keeps collision in the state validator (LVS_DISCRETE) and adds an edge constraint in the motion validator */
class EdgeConstrainedProfile : public OMPLRealVectorMoveProfile
{
protected:
  std::unique_ptr<ompl::base::MotionValidator> createMotionValidator(
      const ompl::geometric::SimpleSetup& simple_setup,
      const std::shared_ptr<const tesseract::environment::Environment>& /*env*/,
      const std::shared_ptr<const tesseract::kinematics::JointGroup>& /*manip*/,
      const OMPLStateExtractor& /*state_extractor*/,
      const std::shared_ptr<ompl::base::StateValidityChecker>& /*svc_without_collision*/) const override
  {
    return std::make_unique<EdgeConstrainedMotionValidator>(simple_setup.getSpaceInformation());
  }
};

void expectSeed() { EXPECT_EQ(ompl::RNG::getSeed(), SEED) << "Randomization seed does not match expected"; }
}  // namespace

TEST(OMPLEITstar, PlansPenetrationFreeWithDiscreteCollisionChecking)  // NOLINT
{
  expectSeed();
  EITstarProblem problem = createEITstarProblem(tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE);
  OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
  PlannerResponse response = ompl_planner.solve(problem.request);
  ASSERT_TRUE(response) << response.message;

  std::vector<Eigen::VectorXd> states;
  for (const auto& i : response.results.flatten(&moveFilter))
    states.push_back(getJointPosition(i.get().as<MoveInstructionPoly>().getWaypoint()));
  tesseract::common::TrajArray traj(static_cast<long>(states.size()), static_cast<long>(problem.joint_ids.size()));
  for (std::size_t k = 0; k < states.size(); ++k)
    traj.row(static_cast<long>(k)) = states[k].transpose();

  // Independent check of the returned path: continuous and finer than the planner, for penetration
  auto manager = problem.env->getContinuousContactManager();
  tesseract::collision::ContactManagerConfig contact_config;
  contact_config.default_margin = ORACLE_CONTACT_MARGIN_M;
  manager->applyContactManagerConfig(contact_config);
  tesseract::collision::CollisionCheckConfig oracle;
  oracle.type = tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS;
  oracle.longest_valid_segment_length = ORACLE_LONGEST_VALID_SEGMENT_RAD;
  oracle.exit_condition = tesseract::collision::CollisionCheckExitType::ALL;
  std::vector<tesseract::collision::ContactResultMap> contacts;
  checkTrajectory(contacts, *manager, *problem.env->getStateSolver(), problem.joint_ids, traj, oracle);
  for (std::size_t k = 0; k < contacts.size(); ++k)
    EXPECT_TRUE(contacts[k].empty()) << "segment " << k << " penetrates";
}

TEST(OMPLEITstar, FailsWithStartInCollisionWithDiscreteCollisionChecking)  // NOLINT
{
  expectSeed();
  EITstarProblem problem = createEITstarProblem(tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE);
  problem.request.instructions = createEITstarProgram(problem, COLLIDING_STATE, end_state);

  OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
  EXPECT_FALSE(ompl_planner.solve(problem.request));
}

TEST(OMPLEITstar, FailsWithGoalInCollisionWithDiscreteCollisionChecking)  // NOLINT
{
  expectSeed();
  EITstarProblem problem = createEITstarProblem(tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE);
  problem.request.instructions = createEITstarProgram(problem, start_state, COLLIDING_STATE);

  OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
  EXPECT_FALSE(ompl_planner.solve(problem.request));
}

TEST(OMPLEITstar, RefusedWhenCollisionIsOnlyInTheMotionValidator)  // NOLINT
{
  for (auto type : { tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS,
                     tesseract::collision::CollisionEvaluatorType::CONTINUOUS })
  {
    EITstarProblem problem = createEITstarProblem(type);
    OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
    EXPECT_THROW(ompl_planner.solve(problem.request), PlannerValidatorIncompatibleError);  // NOLINT
  }
}

TEST(OMPLEITstar, RefusedWhenAConfiguratorBuildsItUnderAnotherType)  // NOLINT
{
  // EIRM* derives from EIT* (EIRMstar.h:70) and inherits its edge check
  const std::vector<OMPLPlannerConfigurator::ConstPtr> configurators = {
    std::make_shared<MislabelledConfigurator<ompl::geometric::EITstar>>(),
    std::make_shared<MislabelledConfigurator<ompl::geometric::EIRMstar>>()
  };
  for (const auto& configurator : configurators)
  {
    ASSERT_EQ(configurator->getType(), OMPLPlannerType::RRTConnect);
    EITstarProblem problem = createEITstarProblem(tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS);
    problem.move_profile->solver_config.planners = { configurator };
    OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
    EXPECT_THROW(ompl_planner.solve(problem.request), PlannerValidatorIncompatibleError);  // NOLINT
  }
}

TEST(OMPLEITstar, RefusedWhenCreateSolverConfigReturnsIt)  // NOLINT
{
  EITstarProblem problem = createEITstarProblem(tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS,
                                                std::make_shared<EITstarSolverConfigProfile>());
  problem.move_profile->solver_config.planners = { std::make_shared<RRTConnectConfigurator>() };
  OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
  EXPECT_THROW(ompl_planner.solve(problem.request), PlannerValidatorIncompatibleError);  // NOLINT
}

TEST(OMPLEITstar, RefusedWhenTheMotionValidatorAddsAnEdgeConstraint)  // NOLINT
{
  EITstarProblem problem = createEITstarProblem(tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE,
                                                std::make_shared<EdgeConstrainedProfile>());
  OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
  EXPECT_THROW(ompl_planner.solve(problem.request), PlannerValidatorIncompatibleError);  // NOLINT
}

TEST(OMPLPlannerValidatorCompatibility, AcceptsEITstarOnlyWithAnExactlyDiscreteMotionValidator)  // NOLINT
{
  // OMPL's default motion validator (collision type NONE leaves it in place)
  auto si = createBareSpaceInformation();
  const ompl::base::MotionValidator& default_validator = *si->getMotionValidator();
  ASSERT_EQ(typeid(default_validator), typeid(ompl::base::DiscreteMotionValidator));
  EXPECT_NO_THROW(checkPlannerHonoursMotionValidator(ompl::geometric::EITstar(si)));   // NOLINT
  EXPECT_NO_THROW(checkPlannerHonoursMotionValidator(ompl::geometric::EIRMstar(si)));  // NOLINT

  // The profile's validator for DISCRETE / LVS_DISCRETE
  si->setMotionValidator(std::make_shared<DiscreteMotionValidator>(si));
  EXPECT_NO_THROW(checkPlannerHonoursMotionValidator(ompl::geometric::EITstar(si)));  // NOLINT

  // Derived from it, with an edge constraint EIT* would skip
  si->setMotionValidator(std::make_shared<EdgeConstrainedMotionValidator>(si));
  EXPECT_THROW(checkPlannerHonoursMotionValidator(ompl::geometric::EITstar(si)),  // NOLINT
               PlannerValidatorIncompatibleError);
  EXPECT_THROW(checkPlannerHonoursMotionValidator(ompl::geometric::EIRMstar(si)),  // NOLINT
               PlannerValidatorIncompatibleError);

  // Planners that call checkMotion are not affected
  EXPECT_NO_THROW(checkPlannerHonoursMotionValidator(ompl::geometric::RRTConnect(si)));  // NOLINT
  EXPECT_NO_THROW(checkPlannerHonoursMotionValidator(ompl::geometric::BITstar(si)));     // NOLINT
  EXPECT_NO_THROW(checkPlannerHonoursMotionValidator(ompl::geometric::AITstar(si)));     // NOLINT
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  // Set the randomization seed for the planners to get repeatable results
  ompl::RNG::setSeed(SEED);

  return RUN_ALL_TESTS();
}
