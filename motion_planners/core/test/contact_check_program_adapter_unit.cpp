#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/types.h>
#include <tesseract/collision/types.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/environment/environment.h>
#include <tesseract/environment/utils.h>
#include <tesseract/environment/commands/add_link_command.h>
#include <tesseract/geometry/impl/sphere.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/state_solver/state_solver.h>
#include <tesseract/motion_planners/contact_check_program_errors.h>
#include <tesseract/motion_planners/utils.h>

using namespace tesseract::collision;
using namespace tesseract::command_language;
using namespace tesseract::environment;
using namespace tesseract::scene_graph;
using tesseract::common::JointId;
using tesseract::common::TrajArray;
using tesseract::motion_planners::contactCheckProgram;

namespace
{
/** @brief Every check_program_mode, so the identity tests cover the whole option space */
const std::array<CollisionCheckProgramType, 6> ALL_PROGRAM_MODES{ CollisionCheckProgramType::ALL,
                                                                  CollisionCheckProgramType::ALL_EXCEPT_START,
                                                                  CollisionCheckProgramType::ALL_EXCEPT_END,
                                                                  CollisionCheckProgramType::START_ONLY,
                                                                  CollisionCheckProgramType::END_ONLY,
                                                                  CollisionCheckProgramType::INTERMEDIATE_ONLY };

/** @brief Every exit condition */
const std::array<CollisionCheckExitType, 3> ALL_EXIT_CONDITIONS{ CollisionCheckExitType::ALL,
                                                                 CollisionCheckExitType::FIRST,
                                                                 CollisionCheckExitType::ONE_PER_STEP };

/**
 * @brief Segment lengths for the LVS evaluators [rad, joint-space norm].
 *
 * The default (0.005) subdivides every segment of the test trajectories; 0.1 subdivides only the long segments of
 * the uneven trajectory (0.35 rad) and leaves its short ones (0.05 rad) whole; max never subdivides.
 */
const std::array<double, 3> LVS_LENGTHS{ CollisionCheckConfig().longest_valid_segment_length,
                                         0.1,
                                         std::numeric_limits<double>::max() };

/** @brief Tolerance for comparing joint states taken from the same trajectory rows (matches checkTrajectoryUnit) */
constexpr double STATE_TOL = 1e-6;

std::string toString(CollisionCheckProgramType mode) { return std::to_string(static_cast<int>(mode)); }
std::string toString(CollisionCheckExitType exit) { return std::to_string(static_cast<int>(exit)); }

/** @brief Exact equality of two joint states, including size; the adapter must reproduce the kernel bit for bit */
bool sameState(const Eigen::VectorXd& a, const Eigen::VectorXd& b)
{
  return a.size() == b.size() && (a.size() == 0 || (a.array() == b.array()).all());
}

/** @brief Assert two ContactTrajectoryResults are identical, field by field, so a failure names the drift */
void expectSameTrajectoryResults(const ContactTrajectoryResults& actual, const ContactTrajectoryResults& expected)
{
  EXPECT_EQ(actual.joint_ids, expected.joint_ids);
  EXPECT_EQ(actual.total_steps, expected.total_steps);
  ASSERT_EQ(actual.steps.size(), expected.steps.size());
  for (std::size_t i = 0; i < expected.steps.size(); ++i)
  {
    SCOPED_TRACE("step " + std::to_string(i));
    const auto& a = actual.steps[i];
    const auto& e = expected.steps[i];
    EXPECT_EQ(a.step, e.step);
    EXPECT_EQ(a.total_substeps, e.total_substeps);
    EXPECT_TRUE(sameState(a.state0, e.state0));
    EXPECT_TRUE(sameState(a.state1, e.state1));
    ASSERT_EQ(a.substeps.size(), e.substeps.size());
    for (std::size_t j = 0; j < e.substeps.size(); ++j)
    {
      SCOPED_TRACE("substep " + std::to_string(j));
      EXPECT_EQ(a.substeps[j].substep, e.substeps[j].substep);
      EXPECT_TRUE(sameState(a.substeps[j].state0, e.substeps[j].state0));
      EXPECT_TRUE(sameState(a.substeps[j].state1, e.substeps[j].state1));
      EXPECT_TRUE(a.substeps[j].contacts == e.substeps[j].contacts);
    }
  }
}

/** @brief Assert two per-step contact vectors are identical */
void expectSameContacts(const std::vector<ContactResultMap>& actual, const std::vector<ContactResultMap>& expected)
{
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i)
  {
    SCOPED_TRACE("contacts index " + std::to_string(i));
    EXPECT_EQ(actual[i].count(), expected[i].count());
    EXPECT_TRUE(actual[i] == expected[i]);
  }
}

/** @brief Total number of contact results across all steps */
long getContactCount(const std::vector<ContactResultMap>& contacts)
{
  long total{ 0 };
  for (const auto& c : contacts)
    total += c.count();
  return total;
}

/** @brief Number of casts LVS subdivision gives a segment between two rows, as checkTrajectory computes it */
int lvsCastCount(const TrajArray& traj, Eigen::Index step, double longest_valid_segment_length)
{
  const double dist = (traj.row(step + 1) - traj.row(step)).norm();
  return static_cast<int>(std::ceil(dist / longest_valid_segment_length));
}
}  // namespace

/**
 * @brief Ports trajectories from tesseract's checkTrajectoryUnit to contactCheckProgram.
 *
 * The environment, sphere and trajectories match tesseract_environment_unit.cpp so that the expected contact counts
 * there apply here unchanged.
 */
class ContactCheckProgramAdapterTest : public testing::Test
{
public:
  Environment::Ptr env = std::make_shared<Environment>();
  std::vector<JointId> joint_ids{ "joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "joint_a6", "joint_a7" };

  /** @brief Only intermediate states are in collision */
  TrajArray traj;
  /** @brief Only the start state is not in collision */
  TrajArray traj2;
  /** @brief Only the end state is not in collision */
  TrajArray traj3;
  /** @brief Two states, the first in collision */
  TrajArray traj4;
  /** @brief Two states, the second in collision */
  TrajArray traj5;
  /** @brief A single state in collision */
  TrajArray traj6;
  /** @brief Alternating short (0.05 rad) and long (0.35 rad) segments, so LVS takes both branches in one walk */
  TrajArray traj_uneven;

  void SetUp() override
  {
    const auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
    const std::filesystem::path urdf(
        locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
    const std::filesystem::path srdf(
        locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
    ASSERT_TRUE(env->init(urdf, srdf, locator));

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

    // Expected contact counts are calibrated for Bullet in checkTrajectoryUnit
    env->setActiveDiscreteContactManager("BulletDiscreteBVHManager");
    env->setActiveContinuousContactManager("BulletCastBVHManager");

    const Eigen::VectorXd start = pose(-0.4);
    const Eigen::VectorXd end = pose(0.4);
    const Eigen::VectorXd in_collision = pose(0.0);

    traj = linspace(start, end, 5);
    traj2 = linspace(start, in_collision, 3);
    traj3 = linspace(in_collision, end, 3);

    traj4.resize(2, start.size());
    traj4.row(0) = in_collision;
    traj4.row(1) = end;

    traj5.resize(2, start.size());
    traj5.row(0) = start;
    traj5.row(1) = in_collision;

    traj6.resize(1, start.size());
    traj6.row(0) = in_collision;

    const std::array<double, 5> uneven_a1{ -0.4, -0.35, 0.0, 0.05, 0.4 };
    traj_uneven.resize(static_cast<Eigen::Index>(uneven_a1.size()), start.size());
    for (std::size_t i = 0; i < uneven_a1.size(); ++i)
      traj_uneven.row(static_cast<Eigen::Index>(i)) = pose(uneven_a1[i]);
  }

  /** @brief The checkTrajectoryUnit arm pose with joint_a1 set to the given value */
  static Eigen::VectorXd pose(double a1)
  {
    Eigen::VectorXd p(7);
    p << a1, 0.2762, 0.0, -1.3348, 0.0, 1.4959, 0.0;
    return p;
  }

  static TrajArray linspace(const Eigen::VectorXd& from, const Eigen::VectorXd& to, Eigen::Index rows)
  {
    TrajArray t(rows, from.size());
    for (Eigen::Index i = 0; i < from.size(); ++i)
      t.col(i) = Eigen::VectorXd::LinSpaced(rows, from(i), to(i));
    return t;
  }

  /** @brief One StateWaypoint move per trajectory row */
  CompositeInstruction toProgram(const TrajArray& t) const
  {
    CompositeInstruction program;
    for (Eigen::Index i = 0; i < t.rows(); ++i)
    {
      const Eigen::VectorXd row = t.row(i).transpose();
      program.push_back(
          MoveInstructionPoly(MoveInstruction(StateWaypoint(joint_ids, row), MoveInstructionType::FREESPACE)));
    }
    return program;
  }

  std::vector<std::pair<std::string, const TrajArray*>> trajectories() const
  {
    return { { "traj", &traj },
             { "traj2", &traj2 },
             { "traj3", &traj3 },
             { "traj4", &traj4 },
             { "traj5", &traj5 },
             { "traj6", &traj6 },
             { "traj_uneven", &traj_uneven } };
  }

  /** @brief Run contactCheckProgram and checkTrajectory on the same trajectory and assert identical results */
  template <typename Manager>
  void expectIdentical(Manager& manager, const TrajArray& t, const CollisionCheckConfig& config) const
  {
    const auto state_solver = env->getStateSolver();
    const CompositeInstruction program = toProgram(t);

    std::vector<ContactResultMap> kernel_contacts;
    const ContactTrajectoryResults kernel =
        tesseract::environment::checkTrajectory(kernel_contacts, manager, *state_solver, joint_ids, t, config);

    std::vector<ContactResultMap> adapter_contacts;
    const ContactTrajectoryResults adapter =
        contactCheckProgram(adapter_contacts, manager, *state_solver, program, config);

    EXPECT_EQ(static_cast<bool>(adapter), static_cast<bool>(kernel));
    expectSameContacts(adapter_contacts, kernel_contacts);
    expectSameTrajectoryResults(adapter, kernel);
  }

  /** @brief Sweep every mode, exit condition and trajectory for one evaluator type */
  template <typename Manager>
  void sweepIdentical(Manager& manager, CollisionEvaluatorType type, const std::vector<double>& lvs_lengths) const
  {
    for (const double lvs : lvs_lengths)
    {
      for (const auto mode : ALL_PROGRAM_MODES)
      {
        for (const auto exit : ALL_EXIT_CONDITIONS)
        {
          for (const auto& [name, t] : trajectories())
          {
            const bool continuous =
                (type == CollisionEvaluatorType::CONTINUOUS || type == CollisionEvaluatorType::LVS_CONTINUOUS);
            if (continuous && t->rows() < 2)
              continue;  // A one-state trajectory is rejected by both; covered by ContinuousSingleStateThrows

            SCOPED_TRACE(name + " lvs=" + std::to_string(lvs) + " mode=" + toString(mode) + " exit=" + toString(exit));
            CollisionCheckConfig config;
            config.type = type;
            config.longest_valid_segment_length = lvs;
            config.check_program_mode = mode;
            config.exit_condition = exit;
            expectIdentical(manager, *t, config);
          }
        }
      }
    }
  }
};

// ---------------------------------------------------------------------------------------------------------------------
// Identity: contactCheckProgram on a program is checkTrajectory on the same trajectory
// ---------------------------------------------------------------------------------------------------------------------

TEST_F(ContactCheckProgramAdapterTest, DiscreteMatchesCheckTrajectory)  // NOLINT
{
  auto manager = env->getDiscreteContactManager();
  sweepIdentical(*manager, CollisionEvaluatorType::DISCRETE, { CollisionCheckConfig().longest_valid_segment_length });
}

TEST_F(ContactCheckProgramAdapterTest, LvsDiscreteMatchesCheckTrajectory)  // NOLINT
{
  auto manager = env->getDiscreteContactManager();
  sweepIdentical(*manager, CollisionEvaluatorType::LVS_DISCRETE, { LVS_LENGTHS.begin(), LVS_LENGTHS.end() });
}

TEST_F(ContactCheckProgramAdapterTest, ContinuousMatchesCheckTrajectory)  // NOLINT
{
  auto manager = env->getContinuousContactManager();
  sweepIdentical(*manager, CollisionEvaluatorType::CONTINUOUS, { CollisionCheckConfig().longest_valid_segment_length });
}

TEST_F(ContactCheckProgramAdapterTest, LvsContinuousMatchesCheckTrajectory)  // NOLINT
{
  auto manager = env->getContinuousContactManager();
  sweepIdentical(*manager, CollisionEvaluatorType::LVS_CONTINUOUS, { LVS_LENGTHS.begin(), LVS_LENGTHS.end() });
}

// ---------------------------------------------------------------------------------------------------------------------
// Ported checkTrajectoryUnit expectations, now asserted on contactCheckProgram
// ---------------------------------------------------------------------------------------------------------------------

TEST_F(ContactCheckProgramAdapterTest, DiscreteAll)  // NOLINT
{
  auto manager = env->getDiscreteContactManager();
  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::DISCRETE;
  config.check_program_mode = CollisionCheckProgramType::ALL;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  const ContactTrajectoryResults results =
      contactCheckProgram(contacts, *manager, *env->getStateSolver(), toProgram(traj), config);
  EXPECT_TRUE(results);
  ASSERT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
  EXPECT_EQ(contacts.at(0).size(), 0);
  EXPECT_EQ(contacts.at(1).size(), 2);
  EXPECT_EQ(contacts.at(2).size(), 2);
  EXPECT_EQ(contacts.at(3).size(), 2);
  EXPECT_EQ(contacts.at(4).size(), 0);
  EXPECT_EQ(getContactCount(contacts), 6);
  EXPECT_EQ(results.numContacts(), 6);
  EXPECT_EQ(results.numSteps(), static_cast<int>(traj.rows()));
  const ContactTrajectoryStepResults& step1 = results.steps.at(1);
  EXPECT_EQ(step1.numContacts(), 2);
  EXPECT_TRUE(step1.state0.isApprox(traj.row(1).transpose(), STATE_TOL));
  EXPECT_TRUE(step1.state1.isApprox(traj.row(1).transpose(), STATE_TOL));
}

// checkTrajectory reports the final state as its own step: contacts has one entry per trajectory state (N), and a
// contact at the final state is recorded at step N - 1 rather than folded into the last segment at step N - 2.
TEST_F(ContactCheckProgramAdapterTest, LvsDiscreteFinalStateIsOwnStep)  // NOLINT
{
  auto manager = env->getDiscreteContactManager();
  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::LVS_DISCRETE;
  config.longest_valid_segment_length = std::numeric_limits<double>::max();
  config.check_program_mode = CollisionCheckProgramType::ALL;
  config.exit_condition = CollisionCheckExitType::ALL;

  {
    std::vector<ContactResultMap> contacts;
    const ContactTrajectoryResults results =
        contactCheckProgram(contacts, *manager, *env->getStateSolver(), toProgram(traj), config);
    EXPECT_TRUE(results);
    ASSERT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), 6);
    EXPECT_EQ(results.numContacts(), 6);
    const ContactTrajectoryStepResults& step1 = results.steps.at(1);
    EXPECT_EQ(step1.numContacts(), 2);
    EXPECT_TRUE(step1.state0.isApprox(traj.row(1).transpose(), STATE_TOL));
    EXPECT_TRUE(step1.state1.isApprox(traj.row(1).transpose(), STATE_TOL));
  }

  {  // traj2 ends in collision: that contact belongs to the last step (N - 1), not the last segment (N - 2)
    std::vector<ContactResultMap> contacts;
    const ContactTrajectoryResults results =
        contactCheckProgram(contacts, *manager, *env->getStateSolver(), toProgram(traj2), config);
    EXPECT_TRUE(results);
    ASSERT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    const ContactTrajectoryStepResults& last = results.steps.at(static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(last.step, static_cast<int>(traj2.rows() - 1));
    EXPECT_EQ(last.numContacts(), 2);
    EXPECT_TRUE(last.state0.isApprox(traj2.row(traj2.rows() - 1).transpose(), STATE_TOL));
    EXPECT_TRUE(last.state1.isApprox(traj2.row(traj2.rows() - 1).transpose(), STATE_TOL));
  }
}

TEST_F(ContactCheckProgramAdapterTest, LvsDiscreteAll)  // NOLINT
{
  auto manager = env->getDiscreteContactManager();
  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::LVS_DISCRETE;
  config.check_program_mode = CollisionCheckProgramType::ALL;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  const ContactTrajectoryResults results =
      contactCheckProgram(contacts, *manager, *env->getStateSolver(), toProgram(traj), config);
  EXPECT_TRUE(results);
  ASSERT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
  EXPECT_EQ(contacts.at(0).size(), 2);
  EXPECT_EQ(contacts.at(1).size(), 2);
  EXPECT_EQ(contacts.at(2).size(), 3);
  EXPECT_EQ(contacts.at(3).size(), 2);
  // checkTrajectoryUnit expects 285 in total and 117 in step 2; this build of Bullet reports two fewer grazing
  // contacts in step 2, identically for checkTrajectory (see LvsDiscreteMatchesCheckTrajectory), so the totals are
  // not ported. The per-step bookkeeping is.
  EXPECT_EQ(getContactCount(contacts), results.numContacts());
  EXPECT_EQ(results.steps.at(1).numContacts(), 80);
  const ContactTrajectoryStepResults most = results.mostCollisionsStep();
  EXPECT_EQ(most.step, 2);
  EXPECT_TRUE(most.state0.isApprox(traj.row(2).transpose(), STATE_TOL));
  EXPECT_TRUE(most.state1.isApprox(traj.row(3).transpose(), STATE_TOL));
  // The substep total is the number of sub-states the walk visits, one per cast (checkTrajectory's end_idx)
  EXPECT_EQ(most.total_substeps, lvsCastCount(traj, 2, config.longest_valid_segment_length));
}

TEST_F(ContactCheckProgramAdapterTest, ContinuousAll)  // NOLINT
{
  auto manager = env->getContinuousContactManager();
  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::CONTINUOUS;
  config.check_program_mode = CollisionCheckProgramType::ALL;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  const ContactTrajectoryResults results =
      contactCheckProgram(contacts, *manager, *env->getStateSolver(), toProgram(traj), config);
  EXPECT_TRUE(results);
  ASSERT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
  EXPECT_EQ(contacts.at(0).size(), 2);
  EXPECT_EQ(contacts.at(1).size(), 2);
  EXPECT_EQ(contacts.at(2).size(), 3);
  EXPECT_EQ(contacts.at(3).size(), 2);
  EXPECT_EQ(getContactCount(contacts), 9);
  EXPECT_EQ(results.numContacts(), 9);
  EXPECT_EQ(results.numSteps(), static_cast<int>(traj.rows()));
  const ContactTrajectoryStepResults& step1 = results.steps.at(1);
  EXPECT_EQ(step1.numContacts(), 2);
  EXPECT_TRUE(step1.state0.isApprox(traj.row(1).transpose(), STATE_TOL));
  EXPECT_TRUE(step1.state1.isApprox(traj.row(2).transpose(), STATE_TOL));
}

TEST_F(ContactCheckProgramAdapterTest, LvsContinuousAll)  // NOLINT
{
  auto manager = env->getContinuousContactManager();
  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
  config.check_program_mode = CollisionCheckProgramType::ALL;
  config.exit_condition = CollisionCheckExitType::ALL;

  std::vector<ContactResultMap> contacts;
  const ContactTrajectoryResults results =
      contactCheckProgram(contacts, *manager, *env->getStateSolver(), toProgram(traj), config);
  EXPECT_TRUE(results);
  ASSERT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
  EXPECT_EQ(contacts.at(0).size(), 2);
  EXPECT_EQ(contacts.at(1).size(), 2);
  EXPECT_EQ(contacts.at(2).size(), 3);
  EXPECT_EQ(contacts.at(3).size(), 2);
  // checkTrajectoryUnit expects 288 in total and 118 in step 2; this build of Bullet reports two fewer grazing
  // contacts in step 2, identically for checkTrajectory (see LvsContinuousMatchesCheckTrajectory), so the totals are
  // not ported. The per-step bookkeeping is.
  EXPECT_EQ(getContactCount(contacts), results.numContacts());
  EXPECT_EQ(results.steps.at(1).numContacts(), 80);
  const ContactTrajectoryStepResults most = results.mostCollisionsStep();
  EXPECT_EQ(most.step, 2);
  EXPECT_TRUE(most.state0.isApprox(traj.row(2).transpose(), STATE_TOL));
  EXPECT_TRUE(most.state1.isApprox(traj.row(3).transpose(), STATE_TOL));
  // The substep total is the number of casts the walk visits (checkTrajectory's end_idx), not the sub-state count
  EXPECT_EQ(most.total_substeps, lvsCastCount(traj, 2, config.longest_valid_segment_length));
}

TEST_F(ContactCheckProgramAdapterTest, ContinuousSingleStateThrows)  // NOLINT
{
  auto manager = env->getContinuousContactManager();
  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::CONTINUOUS;

  std::vector<ContactResultMap> contacts;
  EXPECT_ANY_THROW(contactCheckProgram(contacts, *manager, *env->getStateSolver(), toProgram(traj6), config));
}

// ---------------------------------------------------------------------------------------------------------------------
// Flattening contract
// ---------------------------------------------------------------------------------------------------------------------

// A program must name one set of joints at every waypoint; a waypoint naming different joints cannot be checked as one
// trajectory and must be rejected rather than silently read with the wrong ids.
TEST_F(ContactCheckProgramAdapterTest, MixedJointIdsThrow)  // NOLINT
{
  CompositeInstruction program = toProgram(traj);
  std::vector<JointId> other_ids = joint_ids;
  other_ids.back() = JointId("joint_not_in_program");
  program.push_back(
      MoveInstructionPoly(MoveInstruction(StateWaypoint(other_ids, pose(0.4)), MoveInstructionType::FREESPACE)));

  const auto state_solver = env->getStateSolver();
  std::vector<ContactResultMap> contacts;

  for (const auto type : { CollisionEvaluatorType::DISCRETE, CollisionEvaluatorType::LVS_DISCRETE })
  {
    CollisionCheckConfig config;
    config.type = type;
    auto manager = env->getDiscreteContactManager();
    try
    {
      contactCheckProgram(contacts, *manager, *state_solver, program, config);
      ADD_FAILURE() << "Expected InconsistentJointIdsError";
    }
    catch (const tesseract::motion_planners::InconsistentJointIdsError& e)
    {
      EXPECT_EQ(e.waypointIndex(), static_cast<std::size_t>(traj.rows()));
    }
  }

  for (const auto type : { CollisionEvaluatorType::CONTINUOUS, CollisionEvaluatorType::LVS_CONTINUOUS })
  {
    CollisionCheckConfig config;
    config.type = type;
    auto manager = env->getContinuousContactManager();
    EXPECT_THROW(contactCheckProgram(contacts, *manager, *state_solver, program, config),
                 tesseract::motion_planners::InconsistentJointIdsError);
  }
}

// A waypoint with fewer joints than the first is a different set, not a subset to pad
TEST_F(ContactCheckProgramAdapterTest, SubsetJointIdsThrow)  // NOLINT
{
  CompositeInstruction program = toProgram(traj);
  std::vector<JointId> fewer_ids(joint_ids.begin(), joint_ids.end() - 1);
  program.push_back(MoveInstructionPoly(
      MoveInstruction(StateWaypoint(fewer_ids, pose(0.4).head(6)), MoveInstructionType::FREESPACE)));

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::DISCRETE;
  std::vector<ContactResultMap> contacts;
  auto manager = env->getDiscreteContactManager();
  EXPECT_THROW(contactCheckProgram(contacts, *manager, *env->getStateSolver(), program, config),
               tesseract::motion_planners::InconsistentJointIdsError);
}

// The same joints in another order are the same configuration; the values are reordered to the first waypoint's order
TEST_F(ContactCheckProgramAdapterTest, ReorderedJointIdsMatchOrdered)  // NOLINT
{
  const std::vector<std::size_t> perm{ 6, 0, 5, 1, 4, 2, 3 };
  std::vector<JointId> permuted_ids;
  permuted_ids.reserve(perm.size());
  for (const std::size_t k : perm)
    permuted_ids.push_back(joint_ids[k]);

  CompositeInstruction mixed_order;
  for (Eigen::Index i = 0; i < traj.rows(); ++i)
  {
    const Eigen::VectorXd row = traj.row(i).transpose();
    if (i % 2 == 0)
    {
      mixed_order.push_back(
          MoveInstructionPoly(MoveInstruction(StateWaypoint(joint_ids, row), MoveInstructionType::FREESPACE)));
      continue;
    }
    Eigen::VectorXd permuted(row.size());
    for (std::size_t j = 0; j < perm.size(); ++j)
      permuted(static_cast<Eigen::Index>(j)) = row(static_cast<Eigen::Index>(perm[j]));
    mixed_order.push_back(
        MoveInstructionPoly(MoveInstruction(StateWaypoint(permuted_ids, permuted), MoveInstructionType::FREESPACE)));
  }

  const auto state_solver = env->getStateSolver();
  for (const auto type : { CollisionEvaluatorType::DISCRETE, CollisionEvaluatorType::LVS_DISCRETE })
  {
    SCOPED_TRACE(std::to_string(static_cast<int>(type)));
    CollisionCheckConfig config;
    config.type = type;
    auto manager = env->getDiscreteContactManager();
    std::vector<ContactResultMap> ordered_contacts;
    const auto ordered = contactCheckProgram(ordered_contacts, *manager, *state_solver, toProgram(traj), config);
    std::vector<ContactResultMap> mixed_contacts;
    const auto mixed = contactCheckProgram(mixed_contacts, *manager, *state_solver, mixed_order, config);
    expectSameContacts(mixed_contacts, ordered_contacts);
    expectSameTrajectoryResults(mixed, ordered);
  }

  for (const auto type : { CollisionEvaluatorType::CONTINUOUS, CollisionEvaluatorType::LVS_CONTINUOUS })
  {
    SCOPED_TRACE(std::to_string(static_cast<int>(type)));
    CollisionCheckConfig config;
    config.type = type;
    auto manager = env->getContinuousContactManager();
    std::vector<ContactResultMap> ordered_contacts;
    const auto ordered = contactCheckProgram(ordered_contacts, *manager, *state_solver, toProgram(traj), config);
    std::vector<ContactResultMap> mixed_contacts;
    const auto mixed = contactCheckProgram(mixed_contacts, *manager, *state_solver, mixed_order, config);
    expectSameContacts(mixed_contacts, ordered_contacts);
    expectSameTrajectoryResults(mixed, ordered);
  }
}

// A waypoint whose position vector does not have one value per joint cannot become a trajectory row
TEST_F(ContactCheckProgramAdapterTest, PositionSizeMismatchThrows)  // NOLINT
{
  CompositeInstruction program = toProgram(traj);
  StateWaypoint bad(joint_ids, pose(0.4));
  bad.setPosition(pose(0.4).head(6));
  program.push_back(MoveInstructionPoly(MoveInstruction(bad, MoveInstructionType::FREESPACE)));

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::DISCRETE;
  std::vector<ContactResultMap> contacts;
  auto manager = env->getDiscreteContactManager();
  try
  {
    contactCheckProgram(contacts, *manager, *env->getStateSolver(), program, config);
    ADD_FAILURE() << "Expected JointPositionSizeError";
  }
  catch (const tesseract::motion_planners::JointPositionSizeError& e)
  {
    EXPECT_EQ(e.waypointIndex(), static_cast<std::size_t>(traj.rows()));
  }
}

// A waypoint naming the same joint twice cannot map its values onto one trajectory column per joint. Rejected whether
// the duplicate is in the first waypoint (the reference set) or a later one.
TEST_F(ContactCheckProgramAdapterTest, DuplicateJointIdsThrow)  // NOLINT
{
  std::vector<JointId> duplicate_ids = joint_ids;
  duplicate_ids[1] = joint_ids[0];

  CollisionCheckConfig config;
  config.type = CollisionEvaluatorType::DISCRETE;
  auto manager = env->getDiscreteContactManager();
  const auto state_solver = env->getStateSolver();

  {  // Duplicate in the first waypoint, later waypoints name the full set
    CompositeInstruction program;
    program.push_back(
        MoveInstructionPoly(MoveInstruction(StateWaypoint(duplicate_ids, pose(-0.4)), MoveInstructionType::FREESPACE)));
    program.push_back(
        MoveInstructionPoly(MoveInstruction(StateWaypoint(joint_ids, pose(0.4)), MoveInstructionType::FREESPACE)));
    std::vector<ContactResultMap> contacts;
    try
    {
      contactCheckProgram(contacts, *manager, *state_solver, program, config);
      ADD_FAILURE() << "Expected DuplicateJointIdsError";
    }
    catch (const tesseract::motion_planners::DuplicateJointIdsError& e)
    {
      EXPECT_EQ(e.waypointIndex(), 0U);
    }
  }

  {  // Duplicate in a later waypoint
    CompositeInstruction program = toProgram(traj);
    program.push_back(
        MoveInstructionPoly(MoveInstruction(StateWaypoint(duplicate_ids, pose(0.4)), MoveInstructionType::FREESPACE)));
    std::vector<ContactResultMap> contacts;
    try
    {
      contactCheckProgram(contacts, *manager, *state_solver, program, config);
      ADD_FAILURE() << "Expected DuplicateJointIdsError";
    }
    catch (const tesseract::motion_planners::DuplicateJointIdsError& e)
    {
      EXPECT_EQ(e.waypointIndex(), static_cast<std::size_t>(traj.rows()));
    }
  }
}

// ---------------------------------------------------------------------------------------------------------------------
// START_ONLY / END_ONLY read only the waypoint they check
// ---------------------------------------------------------------------------------------------------------------------

// START_ONLY checks the first waypoint alone. Waypoints it never reads (an unseeded CartesianWaypoint, a different
// joint set) must not make it throw, and the result must equal checkTrajectory's on the full trajectory.
TEST_F(ContactCheckProgramAdapterTest, StartOnlyReadsOnlyFirstWaypoint)  // NOLINT
{
  std::vector<JointId> other_ids = joint_ids;
  other_ids.back() = JointId("joint_not_in_program");

  CompositeInstruction program;
  program.push_back(MoveInstructionPoly(MoveInstruction(
      StateWaypoint(joint_ids, Eigen::VectorXd(traj3.row(0).transpose())), MoveInstructionType::FREESPACE)));
  program.push_back(MoveInstructionPoly(
      MoveInstruction(CartesianWaypoint(Eigen::Isometry3d::Identity()), MoveInstructionType::LINEAR)));
  program.push_back(MoveInstructionPoly(MoveInstruction(
      StateWaypoint(other_ids, Eigen::VectorXd(traj3.row(2).transpose())), MoveInstructionType::FREESPACE)));
  ASSERT_EQ(program.size(), static_cast<std::size_t>(traj3.rows()));

  const auto state_solver = env->getStateSolver();
  for (const auto type : { CollisionEvaluatorType::DISCRETE,
                           CollisionEvaluatorType::LVS_DISCRETE,
                           CollisionEvaluatorType::CONTINUOUS,
                           CollisionEvaluatorType::LVS_CONTINUOUS })
  {
    SCOPED_TRACE(std::to_string(static_cast<int>(type)));
    CollisionCheckConfig config;
    config.type = type;
    config.check_program_mode = CollisionCheckProgramType::START_ONLY;
    const bool continuous =
        (type == CollisionEvaluatorType::CONTINUOUS || type == CollisionEvaluatorType::LVS_CONTINUOUS);

    std::vector<ContactResultMap> kernel_contacts;
    std::vector<ContactResultMap> adapter_contacts;
    ContactTrajectoryResults kernel;
    ContactTrajectoryResults adapter;
    if (continuous)
    {
      auto manager = env->getContinuousContactManager();
      kernel = checkTrajectory(kernel_contacts, *manager, *state_solver, joint_ids, traj3, config);
      adapter = contactCheckProgram(adapter_contacts, *manager, *state_solver, program, config);
    }
    else
    {
      auto manager = env->getDiscreteContactManager();
      kernel = checkTrajectory(kernel_contacts, *manager, *state_solver, joint_ids, traj3, config);
      adapter = contactCheckProgram(adapter_contacts, *manager, *state_solver, program, config);
    }
    EXPECT_TRUE(adapter);  // traj3 starts in collision
    expectSameContacts(adapter_contacts, kernel_contacts);
    expectSameTrajectoryResults(adapter, kernel);
  }
}

// END_ONLY checks the last waypoint alone, with that waypoint's own joint ids. Earlier waypoints it never reads (an
// unseeded CartesianWaypoint first, a different joint set) must not make it throw.
TEST_F(ContactCheckProgramAdapterTest, EndOnlyReadsOnlyLastWaypoint)  // NOLINT
{
  std::vector<JointId> other_ids = joint_ids;
  other_ids.back() = JointId("joint_not_in_program");

  CompositeInstruction program;
  program.push_back(MoveInstructionPoly(
      MoveInstruction(CartesianWaypoint(Eigen::Isometry3d::Identity()), MoveInstructionType::LINEAR)));
  program.push_back(MoveInstructionPoly(MoveInstruction(
      StateWaypoint(other_ids, Eigen::VectorXd(traj2.row(1).transpose())), MoveInstructionType::FREESPACE)));
  program.push_back(MoveInstructionPoly(MoveInstruction(
      StateWaypoint(joint_ids, Eigen::VectorXd(traj2.row(2).transpose())), MoveInstructionType::FREESPACE)));
  ASSERT_EQ(program.size(), static_cast<std::size_t>(traj2.rows()));

  const auto state_solver = env->getStateSolver();
  for (const auto type : { CollisionEvaluatorType::DISCRETE,
                           CollisionEvaluatorType::LVS_DISCRETE,
                           CollisionEvaluatorType::CONTINUOUS,
                           CollisionEvaluatorType::LVS_CONTINUOUS })
  {
    SCOPED_TRACE(std::to_string(static_cast<int>(type)));
    CollisionCheckConfig config;
    config.type = type;
    config.check_program_mode = CollisionCheckProgramType::END_ONLY;
    const bool continuous =
        (type == CollisionEvaluatorType::CONTINUOUS || type == CollisionEvaluatorType::LVS_CONTINUOUS);

    std::vector<ContactResultMap> kernel_contacts;
    std::vector<ContactResultMap> adapter_contacts;
    ContactTrajectoryResults kernel;
    ContactTrajectoryResults adapter;
    if (continuous)
    {
      auto manager = env->getContinuousContactManager();
      kernel = checkTrajectory(kernel_contacts, *manager, *state_solver, joint_ids, traj2, config);
      adapter = contactCheckProgram(adapter_contacts, *manager, *state_solver, program, config);
    }
    else
    {
      auto manager = env->getDiscreteContactManager();
      kernel = checkTrajectory(kernel_contacts, *manager, *state_solver, joint_ids, traj2, config);
      adapter = contactCheckProgram(adapter_contacts, *manager, *state_solver, program, config);
    }
    EXPECT_TRUE(adapter);  // traj2 ends in collision
    expectSameContacts(adapter_contacts, kernel_contacts);
    expectSameTrajectoryResults(adapter, kernel);
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
