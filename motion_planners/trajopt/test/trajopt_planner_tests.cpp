/**
  These tests test the TrajOptArrayPlanner and the TrajOptFreespacePlanner. They primarily check that the correct types
  of costs and constraints are added when the flags like smooth_velocity are specified. However they are not foolproof.
  They only check that at least one term of the correct type is in the cost or constraint vector. If there should be
  more than one, then it might not be caught. This could be improved in the future, but it is better than nothing.

  Additional features that could be tested in the future
  * Configuration costs added correctly
  * Intermediate waypoints added correctly to freespace
  * coeffs set correctly
  * init info is set correctly
  * Seed trajectory is set correctly
  * callbacks are added correctly
  * Number of steps are obeyed for freespace
  * continuous collision checking flag set correctly

  Last updated: July 15, 2019
  Matthew Powelson
*/

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>

// These contain the definitions of the cost types
#include <trajopt/trajectory_costs.hpp>
#include <trajopt_sco/modeling.hpp>
#include <trajopt/collision_terms.hpp>
#include <trajopt/problem_description.hpp>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/types.h>
#include <tesseract/common/utils.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/cereal_serialization.h>
#include <tesseract/common/unit_test_utils.h>

#include <tesseract/kinematics/joint_group.h>

#include <tesseract/scene_graph/scene_state.h>

#include <tesseract/environment/environment.h>

#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/utils.h>

#include <tesseract/motion_planners/trajopt/trajopt_motion_planner.h>
#include <tesseract/motion_planners/trajopt/cereal_serialization.h>
#include <tesseract/motion_planners/trajopt/profile/trajopt_default_move_profile.h>
#include <tesseract/motion_planners/trajopt/profile/trajopt_default_composite_profile.h>
#include <tesseract/motion_planners/trajopt/profile/trajopt_osqp_solver_profile.h>
#include <tesseract/motion_planners/simple/interpolation.h>
#include <tesseract/motion_planners/types.h>
#include <tesseract/motion_planners/utils.h>

#include <tesseract/common/resource_locator.h>

const int NUM_STEPS = 7;

using namespace trajopt;
using namespace tesseract::environment;
using namespace tesseract::scene_graph;
using namespace tesseract::collision;
using namespace tesseract::motion_planners;
using namespace tesseract::command_language;

static const std::string TRAJOPT_DEFAULT_NAMESPACE = "TrajOptMotionPlannerTask";

class TesseractPlanningTrajoptUnit : public ::testing::Test
{
protected:
  Environment::Ptr env_;
  tesseract::common::ManipulatorInfo manip;

  void SetUp() override
  {
    auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
    Environment::Ptr env = std::make_shared<Environment>();
    std::filesystem::path urdf_path(
        locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
    std::filesystem::path srdf_path(
        locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
    EXPECT_TRUE(env->init(urdf_path, srdf_path, locator));
    env_ = env;
    manip.tcp_frame = "tool0";
    manip.working_frame = "base_link";
    manip.manipulator = "manipulator";
    manip.manipulator_ik_solver = "KDLInvKinChainLMA";
  }

  /** @brief Pose of the tcp frame in the working frame, which is the pose a cartesian waypoint term compares */
  Eigen::Isometry3d calcToolPose(const Eigen::VectorXd& position) const
  {
    auto joint_group = env_->getJointGroup(manip.manipulator);
    tesseract::common::LinkIdTransformMap fk = joint_group->calcFwdKin(position);
    // Transform from the root frame to the working frame (usually they are the same)
    return fk.at(manip.working_frame).inverse() * fk.at(manip.tcp_frame);
  }

  /**
   * @brief Solve a freespace move from a joint state to a cartesian waypoint with the default TrajOpt profiles
   * @details The seed is interpolated without IK, so every step of it is at the start state
   * @param cartesian_as_cost Model the cartesian waypoint as a cost instead of the default constraint
   */
  PlannerResponse planJointToCartesian(const Eigen::VectorXd& start_position,
                                       const CartesianWaypoint& goal,
                                       bool cartesian_as_cost) const
  {
    auto joint_group = env_->getJointGroup(manip.manipulator);
    JointWaypoint start{ joint_group->getJointIds(), start_position };

    CompositeInstruction program("TEST_PROFILE");
    program.setManipulatorInfo(manip);
    program.push_back(MoveInstruction(start, MoveInstructionType::FREESPACE, "TEST_PROFILE"));
    program.push_back(MoveInstruction(goal, MoveInstructionType::FREESPACE, "TEST_PROFILE"));

    CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);

    auto move_profile = std::make_shared<TrajOptDefaultMoveProfile>();
    move_profile->cartesian_cost_config.enabled = cartesian_as_cost;
    move_profile->cartesian_constraint_config.enabled = !cartesian_as_cost;
    auto composite_profile = std::make_shared<TrajOptDefaultCompositeProfile>();
    auto solver_profile = std::make_shared<TrajOptOSQPSolverProfile>();

    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
    profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", composite_profile);
    profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

    PlannerRequest request;
    request.instructions = interpolated_program;
    request.env = env_;
    request.profiles = profiles;

    TrajOptMotionPlanner test_planner(TRAJOPT_DEFAULT_NAMESPACE);
    return test_planner.solve(request);
  }
};

namespace tesseract_tests
{
/** @brief Checks if the vector of base class types contains at least one instance of the Derived type */
template <class Base, class Derived>
bool vectorContainsType(std::vector<Base> vector)
{
  bool contains_type = false;
  for (const Base& unit : vector)
  {
    auto* test = dynamic_cast<Derived*>(unit.get());
    contains_type |= (test != nullptr);
  }
  return contains_type;
}

/** @brief Checks if the object passed in is of the derived type */
template <class Base, class Derived>
bool objectIsType(Base unit)
{
  auto* test = dynamic_cast<Derived*>(unit.get());
  bool contains_type = (test != nullptr);

  return contains_type;
}

}  // namespace tesseract_tests

// Test that the boolean flags are adding the correct costs for smoothing and collision
TEST_F(TesseractPlanningTrajoptUnit, TrajoptPlannerBooleanFlagsJointJoint)  // NOLINT
{
  auto joint_group = env_->getJointGroup(manip.manipulator);
  const std::vector<tesseract::common::JointId>& joint_ids = joint_group->getJointIds();

  // Specify a JointWaypoint as the start
  JointWaypoint wp1{ joint_ids, Eigen::VectorXd::Zero(7) };
  wp1.getPosition() << 0, 0, 0, -1.57, 0, 0, 0;

  // Specify a Joint Waypoint as the finish
  JointWaypoint wp2{ joint_ids, Eigen::VectorXd::Zero(7) };
  wp2.getPosition() << 0, 0, 0, 1.57, 0, 0, 0;

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Create a program
  CompositeInstruction program("TEST_PROFILE");
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto move_profile = std::make_shared<TrajOptDefaultMoveProfile>();
  auto composite_profile = std::make_shared<TrajOptDefaultCompositeProfile>();
  auto solver_profile = std::make_shared<TrajOptOSQPSolverProfile>();

  // Serialization
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile, TrajOptDefaultMoveProfile>(move_profile,
                                                                                                          "trajopt_"
                                                                                                          "move_"
                                                                                                          "profile");
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile, TrajOptDefaultCompositeProfile>(
      composite_profile, "trajopt_composite_profile");
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile, TrajOptOSQPSolverProfile>(solver_profile,
                                                                                                         "trajopt_"
                                                                                                         "solver_"
                                                                                                         "profile");

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", composite_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  // Create Planner
  TrajOptMotionPlanner test_planner(TRAJOPT_DEFAULT_NAMESPACE);

  // Create Planning Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env_;
  request.profiles = profiles;

  // Loop over all combinations of these 4. 0001, 0010, 0011, ... , 1111
  for (uint8_t byte = 0; byte < 16; byte++)
  {
    auto t1 = static_cast<bool>(byte & 0x1);
    auto t2 = static_cast<bool>(byte & 0x2);
    auto t3 = static_cast<bool>(byte & 0x4);
    auto t4 = static_cast<bool>(byte & 0x8);

    composite_profile->smooth_velocities = t1;
    composite_profile->smooth_accelerations = t2;
    composite_profile->smooth_jerks = t3;
    composite_profile->collision_constraint_config.enabled = t4;
    composite_profile->collision_cost_config.enabled = t4;

    std::shared_ptr<trajopt::ProblemConstructionInfo> pci = test_planner.createProblem(request);

    trajopt::TrajOptProb::Ptr problem = trajopt::ConstructProblem(*pci);

    EXPECT_EQ((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointVelEqCost>(problem->getCosts())), t1);
    EXPECT_EQ((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointAccEqCost>(problem->getCosts())), t2);
    EXPECT_EQ((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointJerkEqCost>(problem->getCosts())), t3);
    EXPECT_EQ((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::CollisionCost>(problem->getCosts())), t4);
  }
}

// This tests freespace motion b/n 2 joint waypoints
TEST_F(TesseractPlanningTrajoptUnit, TrajoptFreespaceJointJoint)  // NOLINT
{
  auto joint_group = env_->getJointGroup(manip.manipulator);
  const std::vector<tesseract::common::JointId>& joint_ids = joint_group->getJointIds();

  // Specify a JointWaypoint as the start
  JointWaypoint wp1{ joint_ids, Eigen::VectorXd::Zero(7) };
  wp1.getPosition() << 0, 0, 0, -1.57, 0, 0, 0;

  // Specify a Joint Waypoint as the finish
  JointWaypoint wp2{ joint_ids, Eigen::VectorXd::Zero(7) };
  wp2.getPosition() << 0, 0, 0, 1.57, 0, 0, 0;

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Create a program
  CompositeInstruction program("TEST_PROFILE");
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto move_profile = std::make_shared<TrajOptDefaultMoveProfile>();
  auto composite_profile = std::make_shared<TrajOptDefaultCompositeProfile>();
  auto solver_profile = std::make_shared<TrajOptOSQPSolverProfile>();

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", composite_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  // Create Planner
  TrajOptMotionPlanner test_planner(TRAJOPT_DEFAULT_NAMESPACE);

  // Create Planning Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env_;
  request.profiles = profiles;

  {
    move_profile->cartesian_cost_config.enabled = false;
    move_profile->cartesian_constraint_config.enabled = true;
    move_profile->joint_cost_config.enabled = false;
    move_profile->joint_constraint_config.enabled = true;
    std::shared_ptr<trajopt::ProblemConstructionInfo> pci = test_planner.createProblem(request);

    trajopt::TrajOptProb::Ptr problem = trajopt::ConstructProblem(*pci);

    EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::JointPosEqConstraint>(
        problem->getConstraints())));
    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::TrajOptConstraintFromErrFunc>(
        problem->getConstraints())));
    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointPosEqCost>(problem->getCosts())));
    EXPECT_FALSE(
        (tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::TrajOptCostFromErrFunc>(problem->getCosts())));
  }
  {
    move_profile->cartesian_cost_config.enabled = true;
    move_profile->cartesian_constraint_config.enabled = false;
    move_profile->joint_cost_config.enabled = true;
    move_profile->joint_constraint_config.enabled = false;

    std::shared_ptr<trajopt::ProblemConstructionInfo> pci = test_planner.createProblem(request);

    trajopt::TrajOptProb::Ptr problem = trajopt::ConstructProblem(*pci);

    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::JointPosEqConstraint>(
        problem->getConstraints())));
    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::TrajOptConstraintFromErrFunc>(
        problem->getConstraints())));
    EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointPosEqCost>(problem->getCosts())));
    EXPECT_FALSE(
        (tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::TrajOptCostFromErrFunc>(problem->getCosts())));
  }
}

// This tests freespace motion b/n 1 joint waypoint and 1 cartesian waypoint
TEST_F(TesseractPlanningTrajoptUnit, TrajoptFreespaceJointCart)  // NOLINT
{
  auto joint_group = env_->getJointGroup(manip.manipulator);
  const std::vector<tesseract::common::JointId>& joint_ids = joint_group->getJointIds();

  // Specify a JointWaypoint as the start
  JointWaypoint wp1{ joint_ids, Eigen::VectorXd::Zero(7) };
  wp1.getPosition() << 0, 0, 0, -1.57, 0, 0, 0;

  // Specify a CartesianWaypoint as the finish
  CartesianWaypoint wp2{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(-.20, .4, 0.2) *
                         Eigen::Quaterniond(0, 0, 1.0, 0) };

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Create a program
  CompositeInstruction program("TEST_PROFILE");
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto move_profile = std::make_shared<TrajOptDefaultMoveProfile>();
  auto composite_profile = std::make_shared<TrajOptDefaultCompositeProfile>();
  auto solver_profile = std::make_shared<TrajOptOSQPSolverProfile>();

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", composite_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  // Create Planner
  TrajOptMotionPlanner test_planner(TRAJOPT_DEFAULT_NAMESPACE);

  // Create Planning Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env_;
  request.profiles = profiles;

  {
    move_profile->cartesian_cost_config.enabled = false;
    move_profile->cartesian_constraint_config.enabled = true;
    move_profile->joint_cost_config.enabled = false;
    move_profile->joint_constraint_config.enabled = true;
    std::shared_ptr<trajopt::ProblemConstructionInfo> pci = test_planner.createProblem(request);

    trajopt::TrajOptProb::Ptr problem = trajopt::ConstructProblem(*pci);

    EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::JointPosEqConstraint>(
        problem->getConstraints())));
    EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::TrajOptConstraintFromErrFunc>(
        problem->getConstraints())));
    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointPosEqCost>(problem->getCosts())));
    EXPECT_FALSE(
        (tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::TrajOptCostFromErrFunc>(problem->getCosts())));
  }

  {
    move_profile->cartesian_cost_config.enabled = true;
    move_profile->cartesian_constraint_config.enabled = false;
    move_profile->joint_cost_config.enabled = true;
    move_profile->joint_constraint_config.enabled = false;
    std::shared_ptr<trajopt::ProblemConstructionInfo> pci = test_planner.createProblem(request);

    trajopt::TrajOptProb::Ptr problem = trajopt::ConstructProblem(*pci);

    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::JointPosEqConstraint>(
        problem->getConstraints())));
    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::TrajOptConstraintFromErrFunc>(
        problem->getConstraints())));
    EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointPosEqCost>(problem->getCosts())));
    EXPECT_TRUE(
        (tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::TrajOptCostFromErrFunc>(problem->getCosts())));
  }
}

// This tests freespace motion b/n 1 cartesian waypoint and 1 joint waypoint
TEST_F(TesseractPlanningTrajoptUnit, TrajoptFreespaceCartJoint)  // NOLINT
{
  auto joint_group = env_->getJointGroup(manip.manipulator);
  const std::vector<tesseract::common::JointId>& joint_ids = joint_group->getJointIds();

  // Specify a JointWaypoint as the start
  CartesianWaypoint wp1{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(-.20, .4, 0.2) *
                         Eigen::Quaterniond(0, 0, 1.0, 0) };

  // Specify a Joint Waypoint as the finish
  JointWaypoint wp2{ joint_ids, Eigen::VectorXd::Zero(7) };
  wp2.getPosition() << 0, 0, 0, -1.57, 0, 0, 0;

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE");
  start_instruction.getManipulatorInfo().working_frame = "base_link";

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE");

  // Create a program
  CompositeInstruction program("TEST_PROFILE");
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto move_profile = std::make_shared<TrajOptDefaultMoveProfile>();
  auto composite_profile = std::make_shared<TrajOptDefaultCompositeProfile>();
  auto solver_profile = std::make_shared<TrajOptOSQPSolverProfile>();

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", composite_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  // Create Planner
  TrajOptMotionPlanner test_planner(TRAJOPT_DEFAULT_NAMESPACE);

  // Create Planning Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env_;
  request.profiles = profiles;

  {
    move_profile->cartesian_cost_config.enabled = false;
    move_profile->cartesian_constraint_config.enabled = true;
    move_profile->joint_cost_config.enabled = false;
    move_profile->joint_constraint_config.enabled = true;
    std::shared_ptr<trajopt::ProblemConstructionInfo> pci = test_planner.createProblem(request);

    trajopt::TrajOptProb::Ptr problem = trajopt::ConstructProblem(*pci);

    EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::JointPosEqConstraint>(
        problem->getConstraints())));
    EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::TrajOptConstraintFromErrFunc>(
        problem->getConstraints())));
    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointPosEqCost>(problem->getCosts())));
    EXPECT_FALSE(
        (tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::TrajOptCostFromErrFunc>(problem->getCosts())));
  }

  {
    move_profile->cartesian_cost_config.enabled = true;
    move_profile->cartesian_constraint_config.enabled = false;
    move_profile->joint_cost_config.enabled = true;
    move_profile->joint_constraint_config.enabled = false;
    std::shared_ptr<trajopt::ProblemConstructionInfo> pci = test_planner.createProblem(request);

    trajopt::TrajOptProb::Ptr problem = trajopt::ConstructProblem(*pci);

    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::JointPosEqConstraint>(
        problem->getConstraints())));
    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::TrajOptConstraintFromErrFunc>(
        problem->getConstraints())));
    EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointPosEqCost>(problem->getCosts())));
    EXPECT_TRUE(
        (tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::TrajOptCostFromErrFunc>(problem->getCosts())));
  }
}

// This tests freespace motion b/n 2 cartesian waypoints
TEST_F(TesseractPlanningTrajoptUnit, TrajoptFreespaceCartCart)  // NOLINT
{
  // Specify a CartesianWaypoint as the start
  CartesianWaypoint wp1{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(-.20, .4, 0.2) *
                         Eigen::Quaterniond(0, 0, 1.0, 0) };

  // Specify a CartesianWaypoint as the finish
  CartesianWaypoint wp2{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(-.20, .4, 0.2) *
                         Eigen::Quaterniond(0, 0, 1.0, 0) };

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::FREESPACE, "TEST_PROFILE");
  start_instruction.getManipulatorInfo().working_frame = "base_link";

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::FREESPACE, "TEST_PROFILE");
  plan_f1.getManipulatorInfo().working_frame = "base_link";

  // Create a program
  CompositeInstruction program("TEST_PROFILE");
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto move_profile = std::make_shared<TrajOptDefaultMoveProfile>();
  auto composite_profile = std::make_shared<TrajOptDefaultCompositeProfile>();
  auto solver_profile = std::make_shared<TrajOptOSQPSolverProfile>();

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", composite_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  // Create Planner
  TrajOptMotionPlanner test_planner(TRAJOPT_DEFAULT_NAMESPACE);

  // Create Planning Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env_;
  request.profiles = profiles;

  {
    move_profile->cartesian_cost_config.enabled = false;
    move_profile->cartesian_constraint_config.enabled = true;
    move_profile->joint_cost_config.enabled = false;
    move_profile->joint_constraint_config.enabled = true;
    std::shared_ptr<trajopt::ProblemConstructionInfo> pci = test_planner.createProblem(request);

    trajopt::TrajOptProb::Ptr problem = trajopt::ConstructProblem(*pci);

    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::JointPosEqConstraint>(
        problem->getConstraints())));
    EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::TrajOptConstraintFromErrFunc>(
        problem->getConstraints())));
    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointPosEqCost>(problem->getCosts())));
    EXPECT_FALSE(
        (tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::TrajOptCostFromErrFunc>(problem->getCosts())));
  }
  {
    move_profile->cartesian_cost_config.enabled = true;
    move_profile->cartesian_constraint_config.enabled = false;
    move_profile->joint_cost_config.enabled = true;
    move_profile->joint_constraint_config.enabled = false;
    std::shared_ptr<trajopt::ProblemConstructionInfo> pci = test_planner.createProblem(request);

    trajopt::TrajOptProb::Ptr problem = trajopt::ConstructProblem(*pci);

    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::JointPosEqConstraint>(
        problem->getConstraints())));
    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::TrajOptConstraintFromErrFunc>(
        problem->getConstraints())));
    EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointPosEqCost>(problem->getCosts())));
    EXPECT_TRUE(
        (tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::TrajOptCostFromErrFunc>(problem->getCosts())));
  }
}

// This tests that the boolean flags are adding the correct costs for smoothing, collision, and cartesian cnts
// are / added correctly
TEST_F(TesseractPlanningTrajoptUnit, TrajoptPlannerBooleanFlagsCartCart)  // NOLINT
{
  // Specify a JointWaypoint as the start
  CartesianWaypoint wp1{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(-.20, .4, 0.8) *
                         Eigen::Quaterniond(0, 0, 1.0, 0) };

  // Specify a Joint Waypoint as the finish
  CartesianWaypoint wp2{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(.20, .4, 0.8) *
                         Eigen::Quaterniond(0, 0, 1.0, 0) };

  // Define Start Instruction
  MoveInstruction start_instruction(wp1, MoveInstructionType::LINEAR, "TEST_PROFILE");
  start_instruction.getManipulatorInfo().working_frame = "base_link";

  // Define Plan Instructions
  MoveInstruction plan_f1(wp2, MoveInstructionType::LINEAR, "TEST_PROFILE");
  plan_f1.getManipulatorInfo().working_frame = "base_link";

  // Create a program
  CompositeInstruction program("TEST_PROFILE");
  program.setManipulatorInfo(manip);
  program.push_back(start_instruction);
  program.push_back(plan_f1);

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto move_profile = std::make_shared<TrajOptDefaultMoveProfile>();
  auto composite_profile = std::make_shared<TrajOptDefaultCompositeProfile>();
  auto solver_profile = std::make_shared<TrajOptOSQPSolverProfile>();

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", composite_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  // Create Planner
  TrajOptMotionPlanner test_planner(TRAJOPT_DEFAULT_NAMESPACE);

  // Create Planning Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env_;
  request.profiles = profiles;

  std::shared_ptr<trajopt::ProblemConstructionInfo> pci;
  trajopt::TrajOptProb::Ptr problem;

  // Loop over all combinations of these 4. 0001, 0010, 0011, ... , 1111
  for (uint8_t byte = 0; byte < 16; byte++)
  {
    auto t1 = static_cast<bool>(byte & 0x1);
    auto t2 = static_cast<bool>(byte & 0x2);
    auto t3 = static_cast<bool>(byte & 0x4);
    auto t4 = static_cast<bool>(byte & 0x8);

    composite_profile->smooth_velocities = t1;
    composite_profile->smooth_accelerations = t2;
    composite_profile->smooth_jerks = t3;
    composite_profile->collision_constraint_config.enabled = t4;
    composite_profile->collision_cost_config.enabled = t4;

    move_profile->cartesian_cost_config.enabled = false;
    move_profile->cartesian_constraint_config.enabled = true;
    move_profile->joint_cost_config.enabled = false;
    move_profile->joint_constraint_config.enabled = true;

    pci = test_planner.createProblem(request);

    problem = trajopt::ConstructProblem(*pci);

    EXPECT_EQ((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointVelEqCost>(problem->getCosts())), t1);
    EXPECT_EQ((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointAccEqCost>(problem->getCosts())), t2);
    EXPECT_EQ((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointJerkEqCost>(problem->getCosts())), t3);
    EXPECT_EQ((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::CollisionCost>(problem->getCosts())), t4);
  }
  EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::JointPosEqConstraint>(
      problem->getConstraints())));
  EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::TrajOptConstraintFromErrFunc>(
      problem->getConstraints())));
  EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointPosEqCost>(problem->getCosts())));
  EXPECT_FALSE(
      (tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::TrajOptCostFromErrFunc>(problem->getCosts())));
}

// This tests that the terms are being added correctly for joint cnts
TEST_F(TesseractPlanningTrajoptUnit, TrajoptArrayJointConstraint)  // NOLINT
{
  auto joint_group = env_->getJointGroup(manip.manipulator);
  const std::vector<tesseract::common::JointId>& joint_ids = joint_group->getJointIds();

  // Create a program
  CompositeInstruction program("TEST_PROFILE");
  program.setManipulatorInfo(manip);

  // These specify the series of points to be optimized
  for (int ind = 0; ind < NUM_STEPS; ind++)
  {
    // Specify a Joint Waypoint as the finish
    JointWaypoint wp{ joint_ids, Eigen::VectorXd::Zero(7) };
    wp.getPosition() << 0, 0, 0, -1.57 + ind * 0.1, 0, 0, 0;
    MoveInstruction plan_f(wp, MoveInstructionType::FREESPACE, "TEST_PROFILE");
    program.push_back(plan_f);
  }

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto move_profile = std::make_shared<TrajOptDefaultMoveProfile>();
  move_profile->cartesian_cost_config.enabled = false;
  move_profile->cartesian_constraint_config.enabled = true;
  move_profile->joint_cost_config.enabled = false;
  move_profile->joint_constraint_config.enabled = true;
  auto composite_profile = std::make_shared<TrajOptDefaultCompositeProfile>();
  auto solver_profile = std::make_shared<TrajOptOSQPSolverProfile>();

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", composite_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  // Create Planner
  TrajOptMotionPlanner test_planner(TRAJOPT_DEFAULT_NAMESPACE);

  // Create Planning Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env_;
  request.profiles = profiles;

  std::shared_ptr<trajopt::ProblemConstructionInfo> pci = test_planner.createProblem(request);

  trajopt::TrajOptProb::Ptr problem = trajopt::ConstructProblem(*pci);

  EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::JointPosEqConstraint>(
      problem->getConstraints())));
  EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::TrajOptConstraintFromErrFunc>(
      problem->getConstraints())));
  EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointPosEqCost>(problem->getCosts())));
  EXPECT_FALSE(
      (tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::TrajOptCostFromErrFunc>(problem->getCosts())));
}

// This tests that the terms are being added correctly for joint costs
TEST_F(TesseractPlanningTrajoptUnit, TrajoptArrayJointCost)  // NOLINT
{
  auto joint_group = env_->getJointGroup(manip.manipulator);
  const std::vector<tesseract::common::JointId>& joint_ids = joint_group->getJointIds();

  // Create a program
  CompositeInstruction program("TEST_PROFILE");
  program.setManipulatorInfo(manip);

  // These specify the series of points to be optimized
  for (int ind = 0; ind < NUM_STEPS; ind++)
  {
    // Specify a Joint Waypoint as the finish
    JointWaypoint wp{ joint_ids, Eigen::VectorXd::Zero(7) };
    wp.getPosition() << 0, 0, 0, -1.57 + ind * 0.1, 0, 0, 0;
    MoveInstruction plan_f(wp, MoveInstructionType::FREESPACE, "TEST_PROFILE");
    program.push_back(plan_f);
  }

  // Create a seed
  CompositeInstruction interpolated_program = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);

  // Create Profiles
  auto move_profile = std::make_shared<TrajOptDefaultMoveProfile>();
  move_profile->cartesian_cost_config.enabled = true;
  move_profile->cartesian_constraint_config.enabled = false;
  move_profile->joint_cost_config.enabled = true;
  move_profile->joint_constraint_config.enabled = false;

  auto composite_profile = std::make_shared<TrajOptDefaultCompositeProfile>();
  auto solver_profile = std::make_shared<TrajOptOSQPSolverProfile>();

  // Profile Dictionary
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", composite_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", solver_profile);

  // Create Planner
  TrajOptMotionPlanner test_planner(TRAJOPT_DEFAULT_NAMESPACE);

  // Create Planning Request
  PlannerRequest request;
  request.instructions = interpolated_program;
  request.env = env_;
  request.profiles = profiles;

  std::shared_ptr<trajopt::ProblemConstructionInfo> pci = test_planner.createProblem(request);

  trajopt::TrajOptProb::Ptr problem = trajopt::ConstructProblem(*pci);

  EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::JointPosEqConstraint>(
      problem->getConstraints())));
  EXPECT_FALSE((tesseract_tests::vectorContainsType<sco::Constraint::Ptr, trajopt::TrajOptConstraintFromErrFunc>(
      problem->getConstraints())));
  EXPECT_TRUE((tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::JointPosEqCost>(problem->getCosts())));
  EXPECT_FALSE(
      (tesseract_tests::vectorContainsType<sco::Cost::Ptr, trajopt::TrajOptCostFromErrFunc>(problem->getCosts())));
}

// This tests planning to a cartesian waypoint that may turn about the tool z axis. The planner should stop as soon as
// the tool is inside that tolerance instead of going to the exact goal pose.
TEST_F(TesseractPlanningTrajoptUnit, TrajoptFreespaceJointCartToleranced)  // NOLINT
{
  Eigen::VectorXd start_position(7);
  start_position << 0, 0, 0, -1.57, 0, 0, 0;

  // The goal is the start pose turned 0.8 rad about the tool z axis
  const Eigen::Isometry3d goal_pose = calcToolPose(start_position) * Eigen::AngleAxisd(0.8, Eigen::Vector3d::UnitZ());

  // Only the rotation about the tool z axis is free, by up to 0.5 rad either way
  Eigen::Matrix<double, 6, 1> lower_tol = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> upper_tol = Eigen::Matrix<double, 6, 1>::Zero();
  lower_tol(5) = -0.5;
  upper_tol(5) = 0.5;

  // Error of the last state's tool pose from the goal, as [x, y, z, rx, ry, rz] in the goal frame. This is the error
  // the cartesian term applies the tolerance to, so the start state has an rz error of -0.8.
  auto calcReachedError = [&](const PlannerResponse& response) {
    const MoveInstructionPoly* last = response.results.getLastMoveInstruction();
    return tesseract::common::calcTransformError(goal_pose, calcToolPose(getJointPosition(last->getWaypoint())));
  };

  for (bool as_cost : { false, true })
  {
    SCOPED_TRACE(as_cost ? "cartesian cost" : "cartesian constraint");
    PlannerResponse response =
        planJointToCartesian(start_position, CartesianWaypoint(goal_pose, lower_tol, upper_tol), as_cost);
    ASSERT_TRUE(response.successful) << response.message;

    Eigen::VectorXd err = calcReachedError(response);
    for (Eigen::Index i = 0; i < 6; ++i)
    {
      EXPECT_GE(err(i), lower_tol(i) - 1e-3) << "error component " << i;
      EXPECT_LE(err(i), upper_tol(i) + 1e-3) << "error component " << i;
    }

    // The tool turns only until it reaches the edge of the tolerance nearest the start, not to the goal
    EXPECT_NEAR(err(5), lower_tol(5), 1e-3);
  }

  {
    // Without the tolerance the same goal is reached exactly, so the result above comes from the tolerance
    PlannerResponse response = planJointToCartesian(start_position, CartesianWaypoint(goal_pose), false);
    ASSERT_TRUE(response.successful) << response.message;
    EXPECT_LT(calcReachedError(response).norm(), 1e-3);
  }
}

// A cartesian waypoint tolerance is a fixed-size 6-vector, so the wrong-size tolerance the TrajOpt cartesian term
// would reject at plan time cannot be built in the first place: dynamically sized vectors do not compile.
TEST_F(TesseractPlanningTrajoptUnit, TrajoptCartesianToleranceWrongSize)  // NOLINT
{
  static_assert(!std::is_constructible_v<CartesianWaypoint, Eigen::Isometry3d, Eigen::VectorXd, Eigen::VectorXd>);
  static_assert(!std::is_constructible_v<CartesianWaypoint, Eigen::Isometry3d, Eigen::Vector3d, Eigen::Vector3d>);
  static_assert(std::is_constructible_v<CartesianWaypoint,
                                        Eigen::Isometry3d,
                                        Eigen::Matrix<double, 6, 1>,
                                        Eigen::Matrix<double, 6, 1>>);

  CartesianWaypoint goal{ Eigen::Isometry3d::Identity(),
                          Eigen::Matrix<double, 6, 1>::Constant(-0.1),
                          Eigen::Matrix<double, 6, 1>::Constant(0.1) };
  EXPECT_TRUE(CartesianWaypointPoly(goal).isToleranced());
}

// The profile's tolerance override is still dynamically sized, so a wrong size there is caught when the TrajOpt
// cartesian term is built: planning fails with an error instead of reading past the tolerance.
TEST_F(TesseractPlanningTrajoptUnit, TrajoptCartesianToleranceOverrideWrongSize)  // NOLINT
{
  Eigen::VectorXd start_position(7);
  start_position << 0, 0, 0, -1.57, 0, 0, 0;
  const CartesianWaypoint goal{ Eigen::Isometry3d::Identity() * Eigen::Translation3d(-.20, .4, 0.2) *
                                Eigen::Quaterniond(0, 0, 1.0, 0) };

  auto joint_group = env_->getJointGroup(manip.manipulator);
  CompositeInstruction program("TEST_PROFILE");
  program.setManipulatorInfo(manip);
  program.push_back(MoveInstruction(
      JointWaypoint{ joint_group->getJointIds(), start_position }, MoveInstructionType::FREESPACE, "TEST_PROFILE"));
  program.push_back(MoveInstruction(goal, MoveInstructionType::FREESPACE, "TEST_PROFILE"));

  auto move_profile = std::make_shared<TrajOptDefaultMoveProfile>();
  move_profile->cartesian_cost_config.enabled = false;
  move_profile->cartesian_constraint_config.enabled = true;
  move_profile->cartesian_constraint_config.use_tolerance_override = true;
  move_profile->cartesian_constraint_config.lower_tolerance = Eigen::VectorXd::Constant(3, -0.1);
  move_profile->cartesian_constraint_config.upper_tolerance = Eigen::VectorXd::Constant(3, 0.1);

  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", move_profile);
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", std::make_shared<TrajOptDefaultCompositeProfile>());
  profiles->addProfile(TRAJOPT_DEFAULT_NAMESPACE, "TEST_PROFILE", std::make_shared<TrajOptOSQPSolverProfile>());

  PlannerRequest request;
  request.instructions = generateInterpolatedProgram(program, env_, 3.14, 1.0, 3.14, 10);
  request.env = env_;
  request.profiles = profiles;

  TrajOptMotionPlanner planner(TRAJOPT_DEFAULT_NAMESPACE);
  PlannerResponse response = planner.solve(request);
  EXPECT_FALSE(response.successful);
  EXPECT_NE(response.message.find("Expected 1 or 6"), std::string::npos) << response.message;
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
