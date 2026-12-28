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
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/ScopedState.h>
#include <ompl/geometric/SimpleSetup.h>

#include <ompl/util/RandomNumbers.h>

#include <chrono>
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
                                         RRTConnectConfigurator>;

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

namespace
{
/** @brief Joint state that puts the arm through the box added by addBox */
const std::vector<double> IN_COLLISION_STATE = { 0, 0.7, 0.0, 0, 0.0, 0, 0.0 };

/** @brief Joint state with joint_a1 beyond its +2.9668 rad upper limit (lbr_iiwa_14_r820.urdf) */
const std::vector<double> OUTSIDE_LIMITS_STATE = { 3.5, 0.5, 0.0, -1.3348, 0.0, 1.4959, 0.0 };

/** @brief Planning budget [s] a planner that does not reject invalid input would exhaust */
constexpr double INVALID_INPUT_PLANNING_TIME = 10.0;

/**
 * @brief Wall time [s] within which an invalid start/goal must be rejected.
 * @details Rejection costs one environment setup plus a discrete collision check per waypoint (milliseconds); the
 * regression runs until INVALID_INPUT_PLANNING_TIME. Half the planning budget still distinguishes fast rejection from
 * the full timeout, while leaving headroom for Debug builds with coverage instrumentation on 2-core CI runners.
 */
constexpr double INVALID_INPUT_FAIL_FAST_TIME = INVALID_INPUT_PLANNING_TIME / 2;

struct TimedResponse
{
  PlannerResponse response;
  double elapsed{ 0 };
};

/** @brief Whether the program is seeded by the simple planner, which clamps joint states into the limits */
enum class Seeding
{
  INTERPOLATED,
  RAW
};

/** @brief Plan a single freespace segment between two joint states and time the solve call */
TimedResponse solveTwoStateProblem(const std::shared_ptr<const OMPLPlannerConfigurator>& configurator,
                                   const std::vector<double>& swp,
                                   const std::vector<double>& ewp,
                                   tesseract::collision::CollisionEvaluatorType collision_type,
                                   bool optimize,
                                   Seeding seeding = Seeding::INTERPOLATED)
{
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  Environment::Ptr env = std::make_shared<Environment>();
  std::filesystem::path urdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
  std::filesystem::path srdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
  EXPECT_TRUE(env->init(urdf_path, srdf_path, locator));
  addBox(*env);

  tesseract::common::ManipulatorInfo manip;
  manip.manipulator = "manipulator";
  manip.working_frame = "base_link";
  manip.tcp_frame = "tool0";

  auto joint_group = env->getJointGroup(manip.manipulator);
  JointWaypoint wp1{ joint_group->getJointIds(),
                     Eigen::Map<const Eigen::VectorXd>(swp.data(), static_cast<long>(swp.size())) };
  JointWaypoint wp2{ joint_group->getJointIds(),
                     Eigen::Map<const Eigen::VectorXd>(ewp.data(), static_cast<long>(ewp.size())) };

  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(MoveInstruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE"));
  program.push_back(MoveInstruction(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE"));

  auto move_profile = std::make_shared<OMPLRealVectorMoveProfile>();
  move_profile->contact_manager_config.default_margin = 0.025;
  move_profile->collision_check_config.longest_valid_segment_length = 0.1;
  move_profile->collision_check_config.type = collision_type;
  move_profile->solver_config.planning_time = INVALID_INPUT_PLANNING_TIME;
  move_profile->solver_config.optimize = optimize;
  move_profile->solver_config.max_solutions = 2;
  move_profile->solver_config.simplify = false;
  move_profile->solver_config.planners = { configurator, configurator };

  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(OMPL_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);

  PlannerRequest request;
  request.instructions =
      (seeding == Seeding::INTERPOLATED) ? generateInterpolatedProgram(program, env, 3.14, 1.0, 3.14, 10) : program;
  request.env = env;
  request.profiles = profiles;

  OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
  TimedResponse timed;
  const auto t0 = std::chrono::steady_clock::now();
  timed.response = ompl_planner.solve(request);
  timed.elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  return timed;
}
}  // namespace

TYPED_TEST(OMPLTestFixture, OMPLStartStateInCollisionFailsFast)  // NOLINT
{
  const TimedResponse r = solveTwoStateProblem(
      this->configurator, IN_COLLISION_STATE, end_state, tesseract::collision::CollisionEvaluatorType::DISCRETE, true);
  EXPECT_FALSE(r.response);
  EXPECT_NE(r.response.message.find("in collision"), std::string::npos) << r.response.message;
  EXPECT_LT(r.elapsed, INVALID_INPUT_FAIL_FAST_TIME);
  // A rejected problem still hands back the setups built so far, like a failed solve does
  EXPECT_NE(r.response.data, nullptr);
}

TYPED_TEST(OMPLTestFixture, OMPLGoalStateInCollisionFailsFast)  // NOLINT
{
  const TimedResponse r = solveTwoStateProblem(this->configurator,
                                               start_state,
                                               IN_COLLISION_STATE,
                                               tesseract::collision::CollisionEvaluatorType::DISCRETE,
                                               true);
  EXPECT_FALSE(r.response);
  EXPECT_NE(r.response.message.find("in collision"), std::string::npos) << r.response.message;
  EXPECT_LT(r.elapsed, INVALID_INPUT_FAIL_FAST_TIME);
}

TYPED_TEST(OMPLTestFixture, OMPLStartStateInCollisionContinuousFailsFast)  // NOLINT
{
  const TimedResponse r = solveTwoStateProblem(this->configurator,
                                               IN_COLLISION_STATE,
                                               end_state,
                                               tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS,
                                               true);
  EXPECT_FALSE(r.response);
  EXPECT_NE(r.response.message.find("in collision"), std::string::npos) << r.response.message;
  EXPECT_LT(r.elapsed, INVALID_INPUT_FAIL_FAST_TIME);
}

TYPED_TEST(OMPLTestFixture, OMPLStartStateOutsideLimitsFailsFast)  // NOLINT
{
  // Unseeded: the simple planner would clamp the start into the limits before OMPL sees it
  const TimedResponse r = solveTwoStateProblem(this->configurator,
                                               OUTSIDE_LIMITS_STATE,
                                               end_state,
                                               tesseract::collision::CollisionEvaluatorType::DISCRETE,
                                               true,
                                               Seeding::RAW);
  EXPECT_FALSE(r.response);
  EXPECT_NE(r.response.message.find("outside joint limits"), std::string::npos) << r.response.message;
  EXPECT_LT(r.elapsed, INVALID_INPUT_FAIL_FAST_TIME);
}

/** With collision checking disabled OMPL never checks collision, so a colliding start must not be rejected for it */
TEST(OMPLMotionPlannerTest, StartStateInCollisionWithoutCollisionCheckPlans)  // NOLINT
{
  const TimedResponse r = solveTwoStateProblem(std::make_shared<const RRTConnectConfigurator>(),
                                               IN_COLLISION_STATE,
                                               end_state,
                                               tesseract::collision::CollisionEvaluatorType::NONE,
                                               false);
  EXPECT_TRUE(r.response) << r.response.message;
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

/**
 * A cached SimpleSetup (request.data, the replanning path) bypasses the profile's start/goal checks, so the planner
 * itself must reject a start state OMPL will never accept instead of retrying until planning_time.
 */
TEST(OMPLMotionPlannerTest, CachedSetupWithInvalidStartFailsFast)  // NOLINT
{
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  auto env = std::make_shared<Environment>();
  std::filesystem::path urdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
  std::filesystem::path srdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
  ASSERT_TRUE(env->init(urdf_path, srdf_path, locator));

  tesseract::common::ManipulatorInfo manip;
  manip.manipulator = "manipulator";
  manip.working_frame = "base_link";
  manip.tcp_frame = "tool0";

  auto joint_group = env->getJointGroup(manip.manipulator);
  const auto dof = static_cast<unsigned>(joint_group->numJoints());
  const std::vector<tesseract::common::JointId> joint_ids = joint_group->getJointIds();
  const Eigen::MatrixX2d limits = joint_group->getLimits().joint_limits;

  JointWaypoint wp1{ joint_ids,
                     Eigen::Map<const Eigen::VectorXd>(start_state.data(), static_cast<long>(start_state.size())) };
  JointWaypoint wp2{ joint_ids,
                     Eigen::Map<const Eigen::VectorXd>(end_state.data(), static_cast<long>(end_state.size())) };
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  program.push_back(MoveInstruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE"));
  program.push_back(MoveInstruction(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE"));

  auto move_profile = std::make_shared<OMPLRealVectorMoveProfile>();
  move_profile->collision_check_config.type = tesseract::collision::CollisionEvaluatorType::DISCRETE;
  move_profile->solver_config.planning_time = INVALID_INPUT_PLANNING_TIME;
  move_profile->solver_config.optimize = true;
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(OMPL_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);

  // Hand-built setup whose every state is invalid, standing in for a cached problem that went stale
  auto rss = std::make_shared<ompl::base::RealVectorStateSpace>();
  for (unsigned i = 0; i < dof; ++i)
    rss->addDimension(joint_ids[i].name(), limits(i, 0), limits(i, 1));
  auto simple_setup = std::make_shared<ompl::geometric::SimpleSetup>(rss);
  simple_setup->setStateValidityChecker(
      std::make_shared<AlwaysInvalidStateValidator>(simple_setup->getSpaceInformation()));
  ompl::base::ScopedState<> s1(rss), s2(rss);
  for (unsigned i = 0; i < dof; ++i)
  {
    s1[i] = start_state[i];
    s2[i] = end_state[i];
  }
  simple_setup->setStartAndGoalStates(s1, s2);

  PlannerRequest request;
  request.instructions = program;
  request.env = env;
  request.profiles = profiles;
  request.data = std::make_shared<std::vector<std::shared_ptr<ompl::geometric::SimpleSetup>>>(
      std::vector<std::shared_ptr<ompl::geometric::SimpleSetup>>{ simple_setup });

  OMPLMotionPlanner ompl_planner(OMPL_DEFAULT_NAMESPACE);
  const auto t0 = std::chrono::steady_clock::now();
  const PlannerResponse response = ompl_planner.solve(request);
  const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

  EXPECT_FALSE(response);
  EXPECT_NE(response.message.find("Invalid start"), std::string::npos) << response.message;
  EXPECT_LT(elapsed, INVALID_INPUT_FAIL_FAST_TIME);
}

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

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  // Set the randomization seed for the planners to get repeatable results
  ompl::RNG::setSeed(SEED);

  return RUN_ALL_TESTS();
}
