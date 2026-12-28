/**
 * @file ompl_state_clearance_unit.cpp
 * @brief StateCollisionValidator::clearance and the OMPLRealVectorMoveProfile::clearance_distance that enables it
 *
 * @author Jelle Feringa
 * @date November 7, 2026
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
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/StateValidityChecker.h>
#include <ompl/geometric/SimpleSetup.h>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/profile_plugin_factory.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/serialization.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/collision/types.h>
#include <tesseract/environment/environment.h>
#include <tesseract/environment/commands/add_link_command.h>
#include <tesseract/environment/commands/add_kinematics_information_command.h>
#include <tesseract/geometry/impl/sphere.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract/srdf/kinematics_information.h>

#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/move_instruction.h>

#include <tesseract/motion_planners/ompl/cereal_serialization.h>
#include <tesseract/motion_planners/ompl/clearance_errors.h>
#include <tesseract/motion_planners/ompl/compound_state_validator.h>
#include <tesseract/motion_planners/ompl/profile/ompl_real_vector_move_profile.h>
#include <tesseract/motion_planners/ompl/state_collision_validator.h>
#include <tesseract/motion_planners/ompl/utils.h>

using tesseract::motion_planners::ClearanceCollisionTypeError;
using tesseract::motion_planners::ClearanceDistanceOutOfRangeError;
using tesseract::motion_planners::OMPLRealVectorMoveProfile;
using tesseract::motion_planners::OMPLStateExtractor;

namespace
{
/** @brief Radius (m) of the probe sphere and of the obstacle sphere */
constexpr double SPHERE_RADIUS{ 0.1 };

/** @brief x (m) of the obstacle's centre; the probe slides along x towards it */
constexpr double OBSTACLE_X{ 1.0 };

/**
 * @brief y (m) of the probe's rail and the obstacle's centre.
 * @details 2 m from the iiwa base, beyond its 0.82 m reach plus the largest clearance_distance used here, so no arm
 * link is ever the closest object to the probe.
 */
constexpr double LANE_Y{ 2.0 };

/** @brief z (m) of the probe's rail and the obstacle's centre */
constexpr double LANE_Z{ 0.5 };

/** @brief Probe joint travel (m) either side of zero; the obstacle sits within it */
constexpr double PROBE_TRAVEL{ 2.0 };

/** @brief Surface-to-surface distance (m) between probe and obstacle in the measured state */
constexpr double PROBE_GAP{ 0.10 };

/** @brief A clearance_distance (m) larger than PROBE_GAP, so clearance() reports the gap itself */
constexpr double WIDE_CLEARANCE_DISTANCE{ 0.3 };

/** @brief A clearance_distance (m) smaller than PROBE_GAP, so clearance() saturates at it */
constexpr double NARROW_CLEARANCE_DISTANCE{ 0.05 };

/**
 * @brief Tolerance (m) on a sphere-sphere distance.
 * @details Bullet computes sphere-sphere distance in closed form, to double round-off (~1e-15 m); 1e-6 m (1 um) leaves
 * room for a backend that computes it iteratively (GJK) while staying far below any clearance a planner would price.
 */
constexpr double CLEARANCE_TOL{ 1e-6 };

/** @brief Validity margin (m), the default_margin upstream's OMPL planner tests use (ompl_planner_tests.cpp) */
constexpr double VALIDITY_MARGIN{ 0.025 };

/** @brief A probe/obstacle pair margin (m) larger than VALIDITY_MARGIN, so the pair margin, not the default, applies */
constexpr double PAIR_MARGIN{ 0.04 };

/** @brief A gap (m) inside VALIDITY_MARGIN: no contact, but invalid by margin */
constexpr double INSIDE_MARGIN_GAP{ 0.01 };

/** @brief Threads that call one shared validator at once */
constexpr std::size_t NUM_THREADS{ 4 };

/** @brief clearance() calls each thread makes */
constexpr int NUM_EVALUATIONS{ 100 };

/** @brief Extra gap (m) per thread, so each thread's clearance differs from its neighbour's */
constexpr double GAP_STEP{ 0.02 };

/** @brief Name of the probe's prismatic joint */
const std::string PROBE_JOINT{ "clearance_probe_joint" };

/** @brief Name of the joint group that moves the probe */
const std::string PROBE_GROUP{ "clearance_probe" };

/** @brief Gap (m) at the goal of the profile-built problem; any collision free gap works */
constexpr double GOAL_GAP{ 0.2 };

/** @brief Probe joint value (m) that leaves a surface gap of @p gap between probe and obstacle */
double probePositionForGap(double gap) { return OBSTACLE_X - (2.0 * SPHERE_RADIUS) - gap; }

std::shared_ptr<tesseract::scene_graph::Collision> sphereCollision()
{
  auto collision = std::make_shared<tesseract::scene_graph::Collision>();
  collision->geometry = std::make_shared<tesseract::geometry::Sphere>(SPHERE_RADIUS);
  return collision;
}

/** @brief Add a sphere probe on a prismatic joint along x, and a fixed sphere obstacle ahead of it on the same line */
void addProbeAndObstacle(tesseract::environment::Environment& env)
{
  {
    tesseract::scene_graph::Link link("clearance_probe");
    link.collision.push_back(sphereCollision());

    tesseract::scene_graph::Joint joint(PROBE_JOINT);
    joint.parent_link_id = "base_link";
    joint.child_link_id = link.getId();
    joint.type = tesseract::scene_graph::JointType::PRISMATIC;
    joint.axis = Eigen::Vector3d::UnitX();
    joint.parent_to_joint_origin_transform.translation() = Eigen::Vector3d(0, LANE_Y, LANE_Z);
    // Only the position limits matter here; effort, velocity, acceleration and jerk are unused placeholders
    joint.limits = std::make_shared<tesseract::scene_graph::JointLimits>(-PROBE_TRAVEL, PROBE_TRAVEL, 0, 1, 1, 1);
    ASSERT_TRUE(env.applyCommand(std::make_shared<tesseract::environment::AddLinkCommand>(link, joint)));
  }

  {
    tesseract::scene_graph::Link link("clearance_obstacle");
    link.collision.push_back(sphereCollision());

    tesseract::scene_graph::Joint joint("clearance_obstacle_joint");
    joint.parent_link_id = "base_link";
    joint.child_link_id = link.getId();
    joint.type = tesseract::scene_graph::JointType::FIXED;
    joint.parent_to_joint_origin_transform.translation() = Eigen::Vector3d(OBSTACLE_X, LANE_Y, LANE_Z);
    ASSERT_TRUE(env.applyCommand(std::make_shared<tesseract::environment::AddLinkCommand>(link, joint)));
  }
}

/** @brief The iiwa environment with the probe and obstacle, and a one-joint group that moves the probe */
class ClearanceScene
{
public:
  std::shared_ptr<tesseract::environment::Environment> env = std::make_shared<tesseract::environment::Environment>();
  std::shared_ptr<const tesseract::kinematics::JointGroup> manip;
  std::shared_ptr<ompl::base::RealVectorStateSpace> rss = std::make_shared<ompl::base::RealVectorStateSpace>();
  ompl::base::SpaceInformationPtr si;
  OMPLStateExtractor extractor;
  tesseract::collision::ContactManagerConfig contact_config;

  ClearanceScene()
  {
    auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
    const std::filesystem::path urdf_path(
        locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
    const std::filesystem::path srdf_path(
        locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
    if (!env->init(urdf_path, srdf_path, locator))
      throw std::runtime_error("ClearanceScene: failed to load the iiwa environment");
    addProbeAndObstacle(*env);

    tesseract::srdf::KinematicsInformation kin_info;
    kin_info.addJointGroup(PROBE_GROUP, { tesseract::common::JointId(PROBE_JOINT) });
    if (!env->applyCommand(std::make_shared<tesseract::environment::AddKinematicsInformationCommand>(kin_info)))
      throw std::runtime_error("ClearanceScene: failed to add the probe joint group");

    manip = env->getJointGroup(PROBE_GROUP);
    const Eigen::MatrixX2d limits = manip->getLimits().joint_limits;
    rss->addDimension(PROBE_JOINT, limits(0, 0), limits(0, 1));
    si = std::make_shared<ompl::base::SpaceInformation>(rss);
    si->setup();

    extractor = [](const ompl::base::State* state) -> Eigen::Map<Eigen::VectorXd> {
      return tesseract::motion_planners::RealVectorStateSpaceExtractor(state, 1);
    };
  }

  /** @brief The state whose probe surface is @p gap from the obstacle surface */
  ompl::base::ScopedState<ompl::base::RealVectorStateSpace> stateWithGap(double gap) const
  {
    ompl::base::ScopedState<ompl::base::RealVectorStateSpace> state(rss);
    state->values[0] = probePositionForGap(gap);
    return state;
  }

  tesseract::motion_planners::StateCollisionValidator validator(double clearance_distance) const
  {
    return { si, *env, manip, contact_config, extractor, clearance_distance };
  }
};

/** @brief A freespace move instruction to the probe position with surface gap @p gap */
tesseract::command_language::MoveInstruction moveToGap(double gap)
{
  const tesseract::command_language::JointWaypoint wp{ { tesseract::common::JointId(PROBE_JOINT) },
                                                       Eigen::VectorXd::Constant(1, probePositionForGap(gap)) };
  return tesseract::command_language::MoveInstruction(wp, tesseract::command_language::MoveInstructionType::FREESPACE);
}

/** @brief The planning problem the profile builds for a move from PROBE_GAP to GOAL_GAP */
std::unique_ptr<ompl::geometric::SimpleSetup> profileSimpleSetup(const OMPLRealVectorMoveProfile& profile,
                                                                 const ClearanceScene& scene)
{
  tesseract::common::ManipulatorInfo mi;
  mi.manipulator = PROBE_GROUP;
  mi.working_frame = "base_link";
  mi.tcp_frame = "clearance_probe";
  return profile.createSimpleSetup(moveToGap(PROBE_GAP), moveToGap(GOAL_GAP), mi, scene.env);
}

/** @brief A validity checker that only declares the clearance type it claims, and returns @p value as clearance */
class FixedClearanceChecker : public ompl::base::StateValidityChecker
{
public:
  FixedClearanceChecker(double value, ompl::base::StateValidityCheckerSpecs::ClearanceComputationType type)
    : StateValidityChecker(nullptr), value_(value)
  {
    specs_.clearanceComputationType = type;
  }

  bool isValid(const ompl::base::State* /*state*/) const override { return true; }
  double clearance(const ompl::base::State* /*state*/) const override { return value_; }

private:
  double value_;
};

/** @brief Exposes the profile's collision state validator factory */
class ExposedProfile : public OMPLRealVectorMoveProfile
{
public:
  std::unique_ptr<ompl::base::StateValidityChecker> collisionStateValidator(const ClearanceScene& scene) const
  {
    ompl::geometric::SimpleSetup simple_setup(scene.si);
    return createCollisionStateValidator(simple_setup, scene.env, scene.manip, scene.extractor);
  }
};
}  // namespace

TEST(StateCollisionValidator, ClearanceMatchesContactDistance)  // NOLINT
{
  const ClearanceScene scene;
  const auto state = scene.stateWithGap(PROBE_GAP);

  {  // Reporting distance beyond the gap: clearance is the gap
    const auto validator = scene.validator(WIDE_CLEARANCE_DISTANCE);
    ASSERT_TRUE(validator.isValid(state.get()));
    EXPECT_NEAR(validator.clearance(state.get()), PROBE_GAP, CLEARANCE_TOL);
    EXPECT_EQ(validator.getSpecs().clearanceComputationType,
              ompl::base::StateValidityCheckerSpecs::BOUNDED_APPROXIMATE);
  }

  {  // Reporting distance short of the gap: clearance saturates at the reporting distance
    const auto validator = scene.validator(NARROW_CLEARANCE_DISTANCE);
    EXPECT_DOUBLE_EQ(validator.clearance(state.get()), NARROW_CLEARANCE_DISTANCE);
  }

  {  // Default: not computed, so OMPL's base value and specs
    const tesseract::motion_planners::StateCollisionValidator validator(
        scene.si, *scene.env, scene.manip, scene.contact_config, scene.extractor);
    EXPECT_EQ(validator.clearance(state.get()), validator.ompl::base::StateValidityChecker::clearance(state.get()));
    EXPECT_EQ(validator.getSpecs().clearanceComputationType, ompl::base::StateValidityCheckerSpecs::NONE);
  }
}

TEST(StateCollisionValidator, ClearanceIsNegativePenetrationDepth)  // NOLINT
{
  const ClearanceScene scene;
  const auto state = scene.stateWithGap(-PROBE_GAP);
  const auto validator = scene.validator(WIDE_CLEARANCE_DISTANCE);
  EXPECT_FALSE(validator.isValid(state.get()));
  EXPECT_NEAR(validator.clearance(state.get()), -PROBE_GAP, CLEARANCE_TOL);
}

TEST(StateCollisionValidator, ClearanceSubtractsValidityMargin)  // NOLINT
{
  ClearanceScene scene;
  scene.contact_config.default_margin = VALIDITY_MARGIN;

  {  // Valid state: the gap less the margin, the workspace distance to the margin-inflated invalid set
    const auto validator = scene.validator(WIDE_CLEARANCE_DISTANCE);
    const auto state = scene.stateWithGap(PROBE_GAP);
    ASSERT_TRUE(validator.isValid(state.get()));
    EXPECT_NEAR(validator.clearance(state.get()), PROBE_GAP - VALIDITY_MARGIN, CLEARANCE_TOL);
  }

  {  // Inside the margin: invalid, and clearance is negative by how far the margin is violated
    const auto validator = scene.validator(WIDE_CLEARANCE_DISTANCE);
    const auto state = scene.stateWithGap(INSIDE_MARGIN_GAP);
    EXPECT_FALSE(validator.isValid(state.get()));
    EXPECT_NEAR(validator.clearance(state.get()), INSIDE_MARGIN_GAP - VALIDITY_MARGIN, CLEARANCE_TOL);
    EXPECT_LT(validator.clearance(state.get()), 0.0);
  }

  {  // Penetrating: minus the depth, less the margin
    const auto validator = scene.validator(WIDE_CLEARANCE_DISTANCE);
    const auto state = scene.stateWithGap(-PROBE_GAP);
    EXPECT_FALSE(validator.isValid(state.get()));
    EXPECT_NEAR(validator.clearance(state.get()), -PROBE_GAP - VALIDITY_MARGIN, CLEARANCE_TOL);
  }

  {  // Saturation still applies after the margin: 0.075 m reported as 0.05 m
    const auto validator = scene.validator(NARROW_CLEARANCE_DISTANCE);
    const auto state = scene.stateWithGap(PROBE_GAP);
    EXPECT_DOUBLE_EQ(validator.clearance(state.get()), NARROW_CLEARANCE_DISTANCE);
  }
}

TEST(StateCollisionValidator, ClearanceUsesPairMargin)  // NOLINT
{
  ClearanceScene scene;
  scene.contact_config.pair_margin_override_type = tesseract::common::CollisionMarginPairOverrideType::MODIFY;
  scene.contact_config.pair_margin_data.setCollisionMargin(
      tesseract::common::LinkId("clearance_probe"), tesseract::common::LinkId("clearance_obstacle"), PAIR_MARGIN);

  const auto validator = scene.validator(WIDE_CLEARANCE_DISTANCE);
  const auto state = scene.stateWithGap(PROBE_GAP);
  ASSERT_TRUE(validator.isValid(state.get()));
  EXPECT_NEAR(validator.clearance(state.get()), PROBE_GAP - PAIR_MARGIN, CLEARANCE_TOL);
}

TEST(StateCollisionValidator, ClearanceSkipsAllowedPairs)  // NOLINT
{
  ClearanceScene scene;
  scene.contact_config.acm_override_type = tesseract::collision::ACMOverrideType::OR;
  scene.contact_config.acm.addAllowedCollision(
      tesseract::common::LinkId("clearance_probe"), tesseract::common::LinkId("clearance_obstacle"), "test");

  // The only pair within reach is allowed, so nothing is measured and clearance saturates
  const auto validator = scene.validator(WIDE_CLEARANCE_DISTANCE);
  const auto state = scene.stateWithGap(PROBE_GAP);
  ASSERT_TRUE(validator.isValid(state.get()));
  EXPECT_DOUBLE_EQ(validator.clearance(state.get()), WIDE_CLEARANCE_DISTANCE);
}

TEST(StateCollisionValidator, ClearanceDistanceRejectsNegativeAndNonFinite)  // NOLINT
{
  const ClearanceScene scene;
  EXPECT_THROW(scene.validator(-WIDE_CLEARANCE_DISTANCE), ClearanceDistanceOutOfRangeError);                  // NOLINT
  EXPECT_THROW(scene.validator(std::numeric_limits<double>::quiet_NaN()), ClearanceDistanceOutOfRangeError);  // NOLINT
  EXPECT_THROW(scene.validator(std::numeric_limits<double>::infinity()), ClearanceDistanceOutOfRangeError);   // NOLINT
}

TEST(StateCollisionValidator, ClearanceSharedAcrossThreads)  // NOLINT
{
  const ClearanceScene scene;
  const auto validator = scene.validator(WIDE_CLEARANCE_DISTANCE);

  std::vector<ompl::base::ScopedState<ompl::base::RealVectorStateSpace>> states;
  for (std::size_t i = 0; i < NUM_THREADS; ++i)
    states.push_back(scene.stateWithGap(PROBE_GAP + (GAP_STEP * static_cast<double>(i))));

  std::vector<int> mismatches(NUM_THREADS, 0);
  std::atomic<std::size_t> ready{ 0 };
  std::vector<std::thread> threads;
  threads.reserve(NUM_THREADS);
  for (std::size_t i = 0; i < NUM_THREADS; ++i)
  {
    threads.emplace_back([&, i] {
      // Start together, so the calls overlap
      ++ready;
      while (ready.load() < NUM_THREADS)
        std::this_thread::yield();

      const double expected = PROBE_GAP + (GAP_STEP * static_cast<double>(i));
      for (int k = 0; k < NUM_EVALUATIONS; ++k)
      {
        if (std::abs(validator.clearance(states[i].get()) - expected) > CLEARANCE_TOL)
          ++mismatches[i];
      }
    });
  }
  for (auto& thread : threads)
    thread.join();

  EXPECT_EQ(mismatches, std::vector<int>(NUM_THREADS, 0));
}

TEST(OMPLRealVectorMoveProfile, ClearanceDistanceDefaultUnchanged)  // NOLINT
{
  const OMPLRealVectorMoveProfile default_profile;
  EXPECT_EQ(default_profile.clearance_distance, 0.0);

  auto profile = std::make_shared<OMPLRealVectorMoveProfile>();
  EXPECT_TRUE(*profile == default_profile);
  profile->clearance_distance = WIDE_CLEARANCE_DISTANCE;
  EXPECT_FALSE(*profile == default_profile);

  tesseract::common::ProfilePluginFactory plugin_factory;
  {  // YAML without the key keeps the default
    const YAML::Node n = YAML::Load(R"(config:
                                         solver_config:
                                           planning_time: 5.0
                                       )");
    const OMPLRealVectorMoveProfile parsed(n["config"], plugin_factory);
    EXPECT_EQ(parsed.clearance_distance, 0.0);
  }
  {  // YAML with the key
    const YAML::Node n = YAML::Load("config:\n  clearance_distance: " + std::to_string(WIDE_CLEARANCE_DISTANCE));
    const OMPLRealVectorMoveProfile parsed(n["config"], plugin_factory);
    EXPECT_TRUE(parsed == *profile);
  }

  // cereal: XML, JSON and binary round-trips compare with operator==
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile, OMPLRealVectorMoveProfile>(profile,
                                                                                                          "ompl_move_"
                                                                                                          "profile_"
                                                                                                          "clearance");
}

TEST(OMPLRealVectorMoveProfile, ClearanceValidatorFollowsCollisionCheckType)  // NOLINT
{
  const ClearanceScene scene;
  const auto state = scene.stateWithGap(PROBE_GAP);

  ExposedProfile profile;
  profile.clearance_distance = WIDE_CLEARANCE_DISTANCE;

  // Discrete collision checking builds the StateCollisionValidator, which carries clearance_distance
  for (const auto type : { tesseract::collision::CollisionEvaluatorType::DISCRETE,
                           tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE })
  {
    profile.collision_check_config.type = type;
    const auto svc = profile.collisionStateValidator(scene);
    const auto* validator = dynamic_cast<const tesseract::motion_planners::StateCollisionValidator*>(svc.get());
    ASSERT_NE(validator, nullptr);
    EXPECT_NEAR(validator->clearance(state.get()), PROBE_GAP, CLEARANCE_TOL);
  }

  // Without a discrete state validator nothing can compute clearance, so a requested clearance_distance is an error
  for (const auto type : { tesseract::collision::CollisionEvaluatorType::CONTINUOUS,
                           tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS,
                           tesseract::collision::CollisionEvaluatorType::NONE })
  {
    profile.collision_check_config.type = type;
    EXPECT_THROW(profile.collisionStateValidator(scene), ClearanceCollisionTypeError);  // NOLINT

    // ... and the default builds no state collision validator, as before
    profile.clearance_distance = 0.0;
    EXPECT_EQ(profile.collisionStateValidator(scene), nullptr);
    profile.clearance_distance = WIDE_CLEARANCE_DISTANCE;
  }
}

TEST(OMPLRealVectorMoveProfile, PlannerCheckerReportsClearance)  // NOLINT
{
  const ClearanceScene scene;

  // The checker OMPL asks (MaximizeMinClearanceObjective calls si->getStateValidityChecker()->clearance())
  const auto planner_clearance = [&](const OMPLRealVectorMoveProfile& profile, double gap) {
    const auto simple_setup = profileSimpleSetup(profile, scene);
    const ompl::base::SpaceInformationPtr& si = simple_setup->getSpaceInformation();
    ompl::base::ScopedState<ompl::base::RealVectorStateSpace> state(si->getStateSpace());
    state->values[0] = probePositionForGap(gap);
    return std::make_pair(si->getStateValidityChecker()->clearance(state.get()),
                          si->getStateValidityChecker()->getSpecs().clearanceComputationType);
  };

  OMPLRealVectorMoveProfile profile;
  profile.collision_check_config.type = tesseract::collision::CollisionEvaluatorType::DISCRETE;

  {  // Reporting distance beyond the gap: the planner sees the gap
    profile.clearance_distance = WIDE_CLEARANCE_DISTANCE;
    const auto [clearance, type] = planner_clearance(profile, PROBE_GAP);
    EXPECT_NEAR(clearance, PROBE_GAP, CLEARANCE_TOL);
    EXPECT_EQ(type, ompl::base::StateValidityCheckerSpecs::BOUNDED_APPROXIMATE);
  }

  {  // Reporting distance short of the gap: saturated
    profile.clearance_distance = NARROW_CLEARANCE_DISTANCE;
    EXPECT_DOUBLE_EQ(planner_clearance(profile, PROBE_GAP).first, NARROW_CLEARANCE_DISTANCE);
  }

  {  // Default: OMPL's base value and specs, as before
    profile.clearance_distance = 0.0;
    const auto [clearance, type] = planner_clearance(profile, PROBE_GAP);
    const FixedClearanceChecker base_reference(0.0, ompl::base::StateValidityCheckerSpecs::NONE);
    EXPECT_EQ(clearance, base_reference.ompl::base::StateValidityChecker::clearance(nullptr));
    EXPECT_EQ(type, ompl::base::StateValidityCheckerSpecs::NONE);
  }

  {  // No StateCollisionValidator under continuous checking: the profile refuses a clearance_distance
    profile.collision_check_config.type = tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS;
    profile.clearance_distance = WIDE_CLEARANCE_DISTANCE;
    EXPECT_THROW(profileSimpleSetup(profile, scene), ClearanceCollisionTypeError);  // NOLINT
  }
}

TEST(CompoundStateValidator, ClearanceIsMinimumOverComputingChildren)  // NOLINT
{
  using Specs = ompl::base::StateValidityCheckerSpecs;
  constexpr double NEAR_VALUE{ 0.1 };   // m, the smaller of two child clearances
  constexpr double FAR_VALUE{ 0.2 };    // m, the larger
  constexpr double NONE_VALUE{ -1.0 };  // m, returned by a child that declares no clearance computation

  {  // No children: OMPL's base value and specs
    const tesseract::motion_planners::CompoundStateValidator compound;
    EXPECT_EQ(compound.clearance(nullptr), compound.ompl::base::StateValidityChecker::clearance(nullptr));
    EXPECT_EQ(compound.getSpecs().clearanceComputationType, Specs::NONE);
  }

  {  // Only children without clearance (specs NONE) and function children: base value
    tesseract::motion_planners::CompoundStateValidator compound;
    compound.addStateValidator(std::make_shared<FixedClearanceChecker>(NONE_VALUE, Specs::NONE));
    compound.addStateValidator([](const ompl::base::State*) { return true; });
    EXPECT_EQ(compound.clearance(nullptr), compound.ompl::base::StateValidityChecker::clearance(nullptr));
    EXPECT_EQ(compound.getSpecs().clearanceComputationType, Specs::NONE);
  }

  {  // Minimum over the children that compute clearance; a NONE child does not pull it down
    tesseract::motion_planners::CompoundStateValidator compound;
    compound.addStateValidator(std::make_shared<FixedClearanceChecker>(FAR_VALUE, Specs::EXACT));
    compound.addStateValidator(std::make_shared<FixedClearanceChecker>(NONE_VALUE, Specs::NONE));
    compound.addStateValidator(std::make_shared<FixedClearanceChecker>(NEAR_VALUE, Specs::EXACT));
    EXPECT_DOUBLE_EQ(compound.clearance(nullptr), NEAR_VALUE);
    EXPECT_EQ(compound.getSpecs().clearanceComputationType, Specs::EXACT);

    // A lower bound among exact values: the minimum is a lower bound
    compound.addStateValidator(std::make_shared<FixedClearanceChecker>(FAR_VALUE, Specs::BOUNDED_APPROXIMATE));
    EXPECT_EQ(compound.getSpecs().clearanceComputationType, Specs::BOUNDED_APPROXIMATE);

    // An approximation of unknown side: the minimum is only approximate
    compound.addStateValidator(std::make_shared<FixedClearanceChecker>(FAR_VALUE, Specs::APPROXIMATE));
    EXPECT_EQ(compound.getSpecs().clearanceComputationType, Specs::APPROXIMATE);
    EXPECT_DOUBLE_EQ(compound.clearance(nullptr), NEAR_VALUE);
  }
}

TEST(OMPLRealVectorMoveProfile, ClearanceDistanceValidated)  // NOLINT
{
  const ClearanceScene scene;
  const std::vector<double> invalid_values{ -WIDE_CLEARANCE_DISTANCE,
                                            std::numeric_limits<double>::quiet_NaN(),
                                            std::numeric_limits<double>::infinity() };

  // Rejected for every collision check type, whether or not it builds a StateCollisionValidator
  ExposedProfile profile;
  for (const auto type : { tesseract::collision::CollisionEvaluatorType::DISCRETE,
                           tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE,
                           tesseract::collision::CollisionEvaluatorType::CONTINUOUS,
                           tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS,
                           tesseract::collision::CollisionEvaluatorType::NONE })
  {
    profile.collision_check_config.type = type;
    for (const double value : invalid_values)
    {
      profile.clearance_distance = value;
      EXPECT_THROW(profile.collisionStateValidator(scene), ClearanceDistanceOutOfRangeError);  // NOLINT
    }
  }

  // ... and at YAML load (the YAML constructor reports parse failures as std::runtime_error)
  tesseract::common::ProfilePluginFactory plugin_factory;
  for (const std::string value : { "-0.3", ".nan", ".inf" })
  {
    const YAML::Node n = YAML::Load("config:\n  clearance_distance: " + value);
    EXPECT_THROW(OMPLRealVectorMoveProfile(n["config"], plugin_factory), std::runtime_error);  // NOLINT
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
