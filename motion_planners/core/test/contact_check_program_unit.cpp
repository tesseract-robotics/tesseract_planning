#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/types.h>
#include <tesseract/common/utils.h>
#include <tesseract/common/collision_margin_data.h>
#include <tesseract/collision/types.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/environment/environment.h>
#include <tesseract/environment/commands/add_link_command.h>
#include <tesseract/geometry/impl/sphere.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/state_solver/state_solver.h>
#include <tesseract/motion_planners/utils.h>

using namespace tesseract::collision;
using namespace tesseract::command_language;
using namespace tesseract::environment;
using namespace tesseract::scene_graph;

namespace
{
/** @brief How many link entries came back under each continuous collision type */
struct CcTypeCounts
{
  int none{ 0 };
  int time0{ 0 };
  int time1{ 0 };
  int between{ 0 };

  std::string str() const
  {
    return "none=" + std::to_string(none) + " time0=" + std::to_string(time0) + " time1=" + std::to_string(time1) +
           " between=" + std::to_string(between);
  }
};

/**
 * @brief Assert the guarantees the cc_type/cc_time pair carries, and count the segment ends.
 *
 * The type fixes the time, not the reverse. A contact typed Time0 sits at the start of the segment
 * and carries cc_time 0; one typed Time1 sits at the end and carries cc_time 1; a link that took no
 * part in the cast is typed None and keeps a negative time. The converse must not be asserted: the
 * backend chooses Time0 or Time1 over Between from a support-function comparison with its own
 * tolerance, so a Between contact may legitimately carry a time arbitrarily close to 0 or 1.
 *
 * @return A count of the link entries under each type, so a failure says what did come back
 */
CcTypeCounts checkCcTypeInvariants(const std::vector<ContactResultMap>& contacts)
{
  CcTypeCounts counts;
  for (const auto& c : contacts)
  {
    for (const auto& pair : c)
    {
      for (const auto& r : pair.second)
      {
        for (std::size_t j = 0; j < 2; ++j)
        {
          switch (r.cc_type[j])
          {
            case ContinuousCollisionType::CCType_Time0:
              EXPECT_TRUE(tesseract::common::almostEqualRelativeAndAbs(r.cc_time[j], 0.0));
              ++counts.time0;
              break;
            case ContinuousCollisionType::CCType_Time1:
              EXPECT_TRUE(tesseract::common::almostEqualRelativeAndAbs(r.cc_time[j], 1.0));
              ++counts.time1;
              break;
            case ContinuousCollisionType::CCType_Between:
              EXPECT_GE(r.cc_time[j], 0.0);
              EXPECT_LE(r.cc_time[j], 1.0);
              ++counts.between;
              break;
            case ContinuousCollisionType::CCType_None:
              EXPECT_LT(r.cc_time[j], 0.0);
              ++counts.none;
              break;
          }
        }
      }
    }
  }
  return counts;
}
}  // namespace

class ContactCheckProgramTest : public testing::Test
{
public:
  Environment::Ptr env = std::make_shared<Environment>();
  std::vector<tesseract::common::JointId> joint_ids{ "joint_a1", "joint_a2", "joint_a3", "joint_a4",
                                                     "joint_a5", "joint_a6", "joint_a7" };

  void SetUp() override
  {
    const auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
    const std::filesystem::path urdf(
        locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
    const std::filesystem::path srdf(
        locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
    ASSERT_TRUE(env->init(urdf, srdf, locator));

    // Put a sphere in front of the arm so the sweep ends inside it
    Link link_sphere("sphere_attached");
    auto collision = std::make_shared<Collision>();
    collision->origin = Eigen::Isometry3d::Identity();
    collision->origin.translation() = Eigen::Vector3d(0.5, 0, 0.55);
    collision->geometry = std::make_shared<tesseract::geometry::Sphere>(0.15);
    link_sphere.collision.push_back(collision);

    Joint joint_sphere("joint_sphere_attached");
    joint_sphere.parent_link_id = "base_link";
    joint_sphere.child_link_id = link_sphere.getName();
    joint_sphere.type = JointType::FIXED;

    ASSERT_TRUE(env->applyCommand(std::make_shared<AddLinkCommand>(link_sphere, joint_sphere)));
  }

  /**
   * @brief A two-waypoint program whose second waypoint sits inside the sphere
   *
   * The end value is bounded on both sides, not just past the sphere's surface: the continuous
   * manager types a contact Time1 only when its own support-function comparison places the deepest
   * approach at the far end of the cast, and overshooting into the sphere moves that point earlier
   * instead. Measured at longest_valid_segment_length 0.05 from this start, a Time1 comes back for
   * a joint_a1 end value in [-0.33, -0.125]; -0.23 is central, with ~0.1 rad of margin either side.
   */
  CompositeInstruction collidingProgram() const
  {
    Eigen::VectorXd start(7);
    start << -0.4, 0.2762, 0.0, -1.3348, 0.0, 1.4959, 0.0;
    Eigen::VectorXd collision(7);
    collision << -0.23, 0.2762, 0.0, -1.3348, 0.0, 1.4959, 0.0;

    CompositeInstruction program;
    program.push_back(
        MoveInstructionPoly(MoveInstruction(StateWaypoint(joint_ids, start), MoveInstructionType::FREESPACE)));
    program.push_back(
        MoveInstructionPoly(MoveInstruction(StateWaypoint(joint_ids, collision), MoveInstructionType::FREESPACE)));
    return program;
  }

  /**
   * @brief A one-waypoint program whose only state is inside the sphere
   *
   * That state is both the program's start and its end, so it exercises the tie between them.
   */
  CompositeInstruction singleStateCollidingProgram() const
  {
    Eigen::VectorXd position(7);
    position << 0.0, 0.2762, 0.0, -1.3348, 0.0, 1.4959, 0.0;

    CompositeInstruction program;
    program.push_back(
        MoveInstructionPoly(MoveInstruction(StateWaypoint(joint_ids, position), MoveInstructionType::FREESPACE)));
    return program;
  }

  /**
   * @brief A three-waypoint program in which every waypoint's own state is inside the sphere
   *
   * The discrete checks look at states, not sweeps, so each waypoint has to collide on its own.
   * Measured from this arm pose, a single state contacts the sphere for a joint_a1 value in
   * [-0.33, 0.33]; the three waypoints span the middle of that window with at least 0.18 rad of
   * margin at either end.
   */
  CompositeInstruction discreteCollidingProgram() const
  {
    CompositeInstruction program;
    for (const double a1 : { -0.15, 0.0, 0.15 })
    {
      Eigen::VectorXd position(7);
      position << a1, 0.2762, 0.0, -1.3348, 0.0, 1.4959, 0.0;
      program.push_back(
          MoveInstructionPoly(MoveInstruction(StateWaypoint(joint_ids, position), MoveInstructionType::FREESPACE)));
    }
    return program;
  }

  /** @brief A program of states at the given joint_a1 values, the other joints as in discreteCollidingProgram */
  CompositeInstruction a1Program(const std::vector<double>& a1_values) const
  {
    CompositeInstruction program;
    for (const double a1 : a1_values)
    {
      Eigen::VectorXd position(7);
      position << a1, 0.2762, 0.0, -1.3348, 0.0, 1.4959, 0.0;
      program.push_back(
          MoveInstructionPoly(MoveInstruction(StateWaypoint(joint_ids, position), MoveInstructionType::FREESPACE)));
    }
    return program;
  }

  /**
   * @brief A program that alternates between states clear of the sphere and states inside it
   *
   * A single state contacts the sphere for a joint_a1 value in [-0.33, 0.33], so the states at -0.8 and 0.8 are
   * clear and the states at 0 collide: the invalid states are 1 and 3.
   */
  CompositeInstruction alternatingProgram() const { return a1Program({ -0.8, 0.0, 0.8, 0.0, -0.8 }); }
};

// A subdivided segment ends at its last cast, so a contact there is at cc_time 1 and must be
// typed Time1. The segment length is short enough to force subdivision.
TEST_F(ContactCheckProgramTest, LvsContinuousSegmentEndIsTime1)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getContinuousContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
  config.longest_valid_segment_length = 0.05;
  config.check_program_mode = CollisionCheckProgramType::ALL;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  EXPECT_TRUE(
      tesseract::motion_planners::contactCheckProgram(contacts, *manager, *state_solver, collidingProgram(), config));

  ASSERT_FALSE(contacts.empty());
  const CcTypeCounts counts = checkCcTypeInvariants(contacts);
  EXPECT_GT(counts.time1, 0) << "Nothing was typed Time1, so the arm marking the end of a subdivided segment never "
                                "fired. Types seen: "
                             << counts.str();
}

// END_ONLY checks the trajectory's last state by definition of the mode, so a contact there is at
// cc_time 1 and must be typed Time1 rather than Time0.
TEST_F(ContactCheckProgramTest, DiscreteEndOnlyIsTime1)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getDiscreteContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::DISCRETE;
  config.check_program_mode = CollisionCheckProgramType::END_ONLY;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  EXPECT_TRUE(tesseract::motion_planners::contactCheckProgram(
      contacts, *manager, *state_solver, discreteCollidingProgram(), config));

  ASSERT_FALSE(contacts.empty());
  const CcTypeCounts counts = checkCcTypeInvariants(contacts);
  EXPECT_GT(counts.time1, 0) << "The only state END_ONLY checks is the trajectory's end. Types seen: " << counts.str();
  EXPECT_EQ(counts.time0, 0) << "Types seen: " << counts.str();
}

// The discrete walk visits every state; only the last one is the trajectory's end, so it alone is
// typed Time1 and the states before it stay Time0.
TEST_F(ContactCheckProgramTest, DiscreteWalkEndStateIsTime1)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getDiscreteContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::DISCRETE;
  config.check_program_mode = CollisionCheckProgramType::ALL;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  EXPECT_TRUE(tesseract::motion_planners::contactCheckProgram(
      contacts, *manager, *state_solver, discreteCollidingProgram(), config));

  ASSERT_FALSE(contacts.empty());
  const CcTypeCounts counts = checkCcTypeInvariants(contacts);
  EXPECT_GT(counts.time1, 0) << "The trajectory's last state was not typed Time1. Types seen: " << counts.str();
  EXPECT_GT(counts.time0, 0) << "The states before the end must stay Time0. Types seen: " << counts.str();
}

// ALL_EXCEPT_END stops the walk one state early, so the last state it visits is not the
// trajectory's end and nothing may be typed Time1.
TEST_F(ContactCheckProgramTest, LvsContinuousTrimmedEndIsNotTime1)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getContinuousContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
  config.longest_valid_segment_length = 0.05;
  config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_END;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  EXPECT_TRUE(
      tesseract::motion_planners::contactCheckProgram(contacts, *manager, *state_solver, collidingProgram(), config));

  ASSERT_FALSE(contacts.empty());
  const CcTypeCounts counts = checkCcTypeInvariants(contacts);
  EXPECT_GT(counts.between, 0) << "Types seen: " << counts.str();
  EXPECT_EQ(counts.time1, 0) << "The trim stops the walk one cast short of the segment end, so the last cast it "
                                "visits is not that end. Types seen: "
                             << counts.str();
}

TEST_F(ContactCheckProgramTest, DiscreteWalkTrimmedEndIsNotTime1)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getDiscreteContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::DISCRETE;
  config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_END;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  EXPECT_TRUE(tesseract::motion_planners::contactCheckProgram(
      contacts, *manager, *state_solver, discreteCollidingProgram(), config));

  ASSERT_FALSE(contacts.empty());
  const CcTypeCounts counts = checkCcTypeInvariants(contacts);
  EXPECT_GT(counts.time0, 0) << "Types seen: " << counts.str();
  EXPECT_EQ(counts.time1, 0) << "A state visited last only because the walk was trimmed is not the trajectory's end. "
                                "Types seen: "
                             << counts.str();
}

// A continuous manager given one state twice tests a zero length cast, so the contact it reports is
// a point in time rather than a sweep. END_ONLY checks the program's last state, so that point is
// cc_time 1 and the type is Time1 -- never Between, which would claim the contact happened somewhere
// strictly inside an interval that does not exist.
TEST_F(ContactCheckProgramTest, ContinuousEndOnlyIsTime1)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getContinuousContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::CONTINUOUS;
  config.check_program_mode = CollisionCheckProgramType::END_ONLY;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  EXPECT_TRUE(tesseract::motion_planners::contactCheckProgram(
      contacts, *manager, *state_solver, discreteCollidingProgram(), config));

  ASSERT_FALSE(contacts.empty());
  const CcTypeCounts counts = checkCcTypeInvariants(contacts);
  EXPECT_GT(counts.time1, 0) << "The only state END_ONLY checks is the program's end. Types seen: " << counts.str();
  EXPECT_EQ(counts.time0, 0) << "Types seen: " << counts.str();
  EXPECT_EQ(counts.between, 0) << "A single state check spans no interval, so nothing can be between. Types seen: "
                               << counts.str();
}

// The START_ONLY counterpart: the program's first state, so cc_time 0 and Time0.
TEST_F(ContactCheckProgramTest, ContinuousStartOnlyIsTime0)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getContinuousContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::CONTINUOUS;
  config.check_program_mode = CollisionCheckProgramType::START_ONLY;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  EXPECT_TRUE(tesseract::motion_planners::contactCheckProgram(
      contacts, *manager, *state_solver, discreteCollidingProgram(), config));

  ASSERT_FALSE(contacts.empty());
  const CcTypeCounts counts = checkCcTypeInvariants(contacts);
  EXPECT_GT(counts.time0, 0) << "The only state START_ONLY checks is the program's start. Types seen: " << counts.str();
  EXPECT_EQ(counts.time1, 0) << "Types seen: " << counts.str();
  EXPECT_EQ(counts.between, 0) << "A single state check spans no interval, so nothing can be between. Types seen: "
                               << counts.str();
}

// A one-waypoint program's only state is both its start and its end. The start wins the tie, so the
// contact is typed Time0 at cc_time 0 rather than Time1.
TEST_F(ContactCheckProgramTest, DiscreteSingleStateIsTime0)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getDiscreteContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::DISCRETE;
  config.check_program_mode = CollisionCheckProgramType::ALL;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  EXPECT_TRUE(tesseract::motion_planners::contactCheckProgram(
      contacts, *manager, *state_solver, singleStateCollidingProgram(), config));

  ASSERT_FALSE(contacts.empty());
  const CcTypeCounts counts = checkCcTypeInvariants(contacts);
  EXPECT_GT(counts.time0, 0) << "Types seen: " << counts.str();
  EXPECT_EQ(counts.time1, 0) << "A state that is both the start and the end is typed as the start. Types seen: "
                             << counts.str();
}

// The LVS discrete walk subdivides each segment and steps over the sub-states. On the last segment it
// runs one further than on the others, so the program's final state is reached by the walk itself and
// typed Time1 -- no separate end-state check is involved.
TEST_F(ContactCheckProgramTest, LvsDiscreteWalkEndStateIsTime1)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getDiscreteContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::LVS_DISCRETE;
  config.longest_valid_segment_length = 0.05;
  config.check_program_mode = CollisionCheckProgramType::ALL;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  EXPECT_TRUE(tesseract::motion_planners::contactCheckProgram(
      contacts, *manager, *state_solver, discreteCollidingProgram(), config));

  ASSERT_FALSE(contacts.empty());
  const CcTypeCounts counts = checkCcTypeInvariants(contacts);
  EXPECT_GT(counts.time1, 0) << "The walk reaches the program's final state on the last segment. Types seen: "
                             << counts.str();
  EXPECT_GT(counts.time0, 0) << "Types seen: " << counts.str();
}

// Every invalid state is reported, in order, not only the first
TEST_F(ContactCheckProgramTest, InvalidStepIndicesAreComplete)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getDiscreteContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::DISCRETE;
  config.check_program_mode = CollisionCheckProgramType::ALL;

  const std::vector<std::size_t> all_invalid{ 1, 3 };
  for (const auto exit_condition : { CollisionCheckExitType::ONE_PER_STEP, CollisionCheckExitType::ALL })
  {
    config.exit_condition = exit_condition;
    std::vector<ContactResultMap> contacts;
    const ContactTrajectoryResults results = tesseract::motion_planners::contactCheckProgram(
        contacts, *manager, *state_solver, alternatingProgram(), config);
    EXPECT_TRUE(results);
    EXPECT_EQ(tesseract::motion_planners::getInvalidStepIndices(results), all_invalid);
  }

  // FIRST stops at the first invalid state, so it alone is reported
  config.exit_condition = CollisionCheckExitType::FIRST;
  std::vector<ContactResultMap> contacts;
  const ContactTrajectoryResults results =
      tesseract::motion_planners::contactCheckProgram(contacts, *manager, *state_solver, alternatingProgram(), config);
  EXPECT_EQ(tesseract::motion_planners::getInvalidStepIndices(results), std::vector<std::size_t>{ 1 });

  // A valid trajectory has no invalid indices
  config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
  const ContactTrajectoryResults valid_results = tesseract::motion_planners::contactCheckProgram(
      contacts, *manager, *state_solver, a1Program({ -0.8, 0.8 }), config);
  EXPECT_FALSE(valid_results);
  EXPECT_TRUE(tesseract::motion_planners::getInvalidStepIndices(valid_results).empty());
}

// For a longest valid segment check the index is the segment's; all colliding segments are reported
TEST_F(ContactCheckProgramTest, LvsInvalidStepIndicesAreComplete)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getDiscreteContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::LVS_DISCRETE;
  config.longest_valid_segment_length = 0.05;
  config.check_program_mode = CollisionCheckProgramType::ALL;
  config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;

  // Segments 0 and 2 cross the sphere, segment 1 stays clear of it on the far side
  std::vector<ContactResultMap> contacts;
  const ContactTrajectoryResults results = tesseract::motion_planners::contactCheckProgram(
      contacts, *manager, *state_solver, a1Program({ -0.8, 0.8, 1.2, -0.8 }), config);
  EXPECT_EQ(tesseract::motion_planners::getInvalidStepIndices(results), (std::vector<std::size_t>{ 0, 2 }));
}

// Relaxation lowers every positive margin by the relaxation, never below zero, and leaves the others alone
TEST(ContactCheckProgramMarginRelaxation, RelaxCollisionMarginData)  // NOLINT
{
  using tesseract::common::CollisionMarginData;
  using tesseract::common::CollisionMarginPairData;
  using tesseract::common::PairsCollisionMarginData;

  PairsCollisionMarginData pairs;
  pairs[tesseract::common::LinkIdPair(tesseract::common::LinkId("a"), tesseract::common::LinkId("b"))] = 0.01;
  pairs[tesseract::common::LinkIdPair(tesseract::common::LinkId("a"), tesseract::common::LinkId("c"))] = 0.08;
  pairs[tesseract::common::LinkIdPair(tesseract::common::LinkId("b"), tesseract::common::LinkId("c"))] = -0.01;
  const CollisionMarginData margins(0.05, CollisionMarginPairData(pairs));

  // Zero, the default, leaves the margins unchanged
  EXPECT_TRUE(tesseract::motion_planners::relaxCollisionMarginData(margins, 0) == margins);

  const CollisionMarginData relaxed = tesseract::motion_planners::relaxCollisionMarginData(margins, 0.02);
  EXPECT_NEAR(relaxed.getDefaultCollisionMargin(), 0.03, 1e-12);
  EXPECT_NEAR(relaxed.getCollisionMargin("a", "b"), 0.0, 1e-12);
  EXPECT_NEAR(relaxed.getCollisionMargin("a", "c"), 0.06, 1e-12);
  EXPECT_NEAR(relaxed.getCollisionMargin("b", "c"), -0.01, 1e-12);

  EXPECT_THROW(tesseract::motion_planners::relaxCollisionMarginData(margins, -0.01), std::invalid_argument);  // NOLINT
}

// With margin m and relaxation r a state whose clearance lies between m - r and m passes, one below m - r fails,
// and without relaxation both fail
TEST_F(ContactCheckProgramTest, MarginRelaxationAcceptsWithinBudget)  // NOLINT
{
  const auto state_solver = env->getStateSolver();
  const auto manager = env->getDiscreteContactManager();
  manager->setActiveCollisionObjects(env->getJointGroup("manipulator")->getActiveLinkIds());

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::DISCRETE;
  config.check_program_mode = CollisionCheckProgramType::ALL;
  config.exit_condition = CollisionCheckExitType::ALL;

  // Measure the clearance of a state clear of the sphere
  const CompositeInstruction program = a1Program({ 0.6 });
  manager->setDefaultCollisionMargin(0.5);
  std::vector<ContactResultMap> contacts;
  const ContactTrajectoryResults measured =
      tesseract::motion_planners::contactCheckProgram(contacts, *manager, *state_solver, program, config);
  ASSERT_TRUE(measured);
  double clearance = std::numeric_limits<double>::max();
  for (const auto& contact_map : contacts)
    for (const auto& pair : contact_map)
      for (const auto& r : pair.second)
        clearance = std::min(clearance, r.distance);
  ASSERT_GT(clearance, 0.03);
  ASSERT_LT(clearance, 0.4);

  const auto invalid = [&](double margin, double relaxation) {
    manager->setCollisionMarginData(tesseract::common::CollisionMarginData(margin));
    manager->setCollisionMarginData(
        tesseract::motion_planners::relaxCollisionMarginData(manager->getCollisionMarginData(), relaxation));
    return static_cast<bool>(
        tesseract::motion_planners::contactCheckProgram(contacts, *manager, *state_solver, program, config));
  };

  const double r = 0.02;
  // Default relaxation zero: the result is that of the plain margin
  EXPECT_FALSE(invalid(clearance - 0.01, 0));
  EXPECT_TRUE(invalid(clearance + 0.01, 0));
  // Clearance between m - r and m: passes only with the relaxation
  EXPECT_FALSE(invalid(clearance + 0.01, r));
  // Clearance below m - r: fails even with the relaxation
  EXPECT_TRUE(invalid(clearance + 0.03, r));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
