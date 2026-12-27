/**
 * @file torque_limits_tests.cpp
 * @brief Tests of the rigid-body dynamics and of the torque limits of the toppra time parameterization
 *
 * @author Jelle Feringa
 * @date December 6, 2026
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
#include <cmath>
#include <fstream>
#include <random>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <pinocchio/multibody.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <string>
#include <utility>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/toppra/rigid_body_dynamics.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization_profiles.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/environment/environment.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/move_instruction.h>

using namespace tesseract::time_parameterization;
using namespace tesseract::command_language;

namespace
{
constexpr double GRAVITY = 9.81;

/** @brief A link of the test arms: its mass sits on its x axis, with the same inertia about every axis */
struct LinkSpec
{
  double mass;
  double center_of_mass;
  double inertia;
  double length;
};

/**
 * @brief A serial arm in the x-y plane of its links, every joint about the same axis, as a URDF
 * @param axis The joint axis: "0 0 1" keeps the arm horizontal, "0 1 0" makes gravity act on it
 */
std::string arm(const std::vector<LinkSpec>& links, const std::string& axis, double effort)
{
  std::ostringstream urdf;
  urdf << R"(<robot name="arm" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="false">)"
       << R"(<link name="base_link"/>)";
  std::string parent = "base_link";
  double offset = 0;
  for (std::size_t i = 0; i < links.size(); ++i)
  {
    const std::size_t n = i + 1;
    const LinkSpec& l = links[i];
    urdf << R"(<link name="link_)" << n << R"("><inertial><origin xyz=")" << l.center_of_mass
         << R"( 0 0"/><mass value=")" << l.mass << R"("/><inertia ixx=")" << l.inertia << R"(" ixy="0" ixz="0" iyy=")"
         << l.inertia << R"(" iyz="0" izz=")" << l.inertia << R"("/></inertial></link>)";
    urdf << R"(<joint name="joint_)" << n << R"(" type="revolute"><parent link=")" << parent
         << R"("/><child link="link_)" << n << R"("/><origin xyz=")" << offset << R"( 0 0"/><axis xyz=")" << axis
         << R"("/><limit lower="-3" upper="3" effort=")" << effort
         << R"(" velocity="100" acceleration="1000"/></joint>)";
    parent = "link_" + std::to_string(n);
    offset = l.length;
  }
  urdf << R"(<link name="tool0"/><joint name="joint_tool0" type="fixed"><parent link=")" << parent
       << R"("/><child link="tool0"/><origin xyz=")" << offset << R"( 0 0"/></joint></robot>)";
  return urdf.str();
}

std::string srdf()
{
  return R"(<robot name="arm"><group name="manipulator"><chain base_link="base_link" tip_link="tool0"/></group></robot>)";
}

std::shared_ptr<tesseract::environment::Environment> createEnvironment(const std::string& urdf)
{
  auto env = std::make_shared<tesseract::environment::Environment>();
  EXPECT_TRUE(env->init(urdf, srdf(), std::make_shared<tesseract::common::GeneralResourceLocator>()));
  return env;
}

std::vector<tesseract::common::JointId> jointIds(std::size_t count)
{
  std::vector<tesseract::common::JointId> ids;
  for (std::size_t i = 1; i <= count; ++i)
    ids.emplace_back("joint_" + std::to_string(i));
  return ids;
}

RigidBodyDynamics createDynamics(const tesseract::environment::Environment& env,
                                 std::size_t joints,
                                 const std::vector<Payload>& payloads = {})
{
  return { *env.getSceneGraph(), env.getState(), jointIds(joints), tesseract::common::LinkId("base_link"), payloads };
}

Eigen::VectorXd vec(std::initializer_list<double> values)
{
  Eigen::VectorXd v(static_cast<Eigen::Index>(values.size()));
  Eigen::Index i = 0;
  for (const double value : values)
    v[i++] = value;
  return v;
}

const LinkSpec PENDULUM{ 2.0, 0.5, 0.1, 1.0 };

/** @brief The inertia of the pendulum about its joint */
double pendulumInertia()
{
  return PENDULUM.inertia + (PENDULUM.mass * PENDULUM.center_of_mass * PENDULUM.center_of_mass);
}
}  // namespace

TEST(RigidBodyDynamicsUnit, pendulumAgainstGravity)  // NOLINT
{
  // About y the arm swings in the vertical x-z plane; holding it at q takes -m g r cos(q)
  auto env = createEnvironment(arm({ PENDULUM }, "0 1 0", 100));
  const RigidBodyDynamics dynamics = createDynamics(*env, 1);
  EXPECT_EQ(dynamics.numJoints(), 1);

  const double hold = PENDULUM.mass * GRAVITY * PENDULUM.center_of_mass;
  for (const double q : { -1.0, 0.0, 0.4, 1.5707963267948966 })
  {
    EXPECT_NEAR(dynamics.gravity(vec({ q }))[0], -hold * std::cos(q), 1e-9);
    EXPECT_NEAR(dynamics.inverseDynamics(vec({ q }), vec({ 3.0 }), vec({ 2.0 }))[0],
                (pendulumInertia() * 2.0) - (hold * std::cos(q)),
                1e-9);
  }
}

TEST(RigidBodyDynamicsUnit, payloadOnTheToolFrame)  // NOLINT
{
  auto env = createEnvironment(arm({ PENDULUM }, "0 1 0", 100));
  Payload payload;
  payload.link = tesseract::common::LinkId("tool0");
  payload.mass = 1.5;
  payload.center_of_mass = Eigen::Vector3d(0.2, 0, 0);
  payload.inertia = 0.01 * Eigen::Matrix3d::Identity();
  const RigidBodyDynamics dynamics = createDynamics(*env, 1, { payload });

  // The payload sits at 1.2 m from the joint
  const double hold = GRAVITY * ((PENDULUM.mass * PENDULUM.center_of_mass) + (payload.mass * 1.2));
  const double inertia = pendulumInertia() + 0.01 + (payload.mass * 1.2 * 1.2);
  EXPECT_NEAR(dynamics.gravity(vec({ 0.3 }))[0], -hold * std::cos(0.3), 1e-9);
  EXPECT_NEAR(dynamics.inverseDynamics(vec({ 0.0 }), vec({ 0.0 }), vec({ 1.0 }))[0], inertia - hold, 1e-9);

  payload.link = tesseract::common::LinkId("missing");
  EXPECT_ANY_THROW(createDynamics(*env, 1, { payload }));  // NOLINT
}

TEST(RigidBodyDynamicsUnit, twoLinkArmMatchesClosedForm)  // NOLINT
{
  // The textbook planar two-link arm, horizontal: inertia, centripetal and Coriolis terms, no gravity
  const LinkSpec l1{ 3.0, 0.4, 0.2, 0.9 };
  const LinkSpec l2{ 1.5, 0.3, 0.05, 0.6 };
  auto env = createEnvironment(arm({ l1, l2 }, "0 0 1", 100));
  const RigidBodyDynamics dynamics = createDynamics(*env, 2);

  const Eigen::VectorXd q = vec({ 0.3, -0.8 });
  const Eigen::VectorXd v = vec({ 1.1, -0.7 });
  const Eigen::VectorXd a = vec({ -0.5, 2.0 });

  const double c2 = std::cos(q[1]);
  const double h = l2.mass * l1.length * l2.center_of_mass * std::sin(q[1]);
  const double m11 = l1.inertia + l2.inertia + (l1.mass * l1.center_of_mass * l1.center_of_mass) +
                     (l2.mass * ((l1.length * l1.length) + (l2.center_of_mass * l2.center_of_mass) +
                                 (2.0 * l1.length * l2.center_of_mass * c2)));
  const double m12 =
      l2.inertia + (l2.mass * ((l2.center_of_mass * l2.center_of_mass) + (l1.length * l2.center_of_mass * c2)));
  const double m22 = l2.inertia + (l2.mass * l2.center_of_mass * l2.center_of_mass);
  const double tau1 = (m11 * a[0]) + (m12 * a[1]) - (h * ((2.0 * v[0] * v[1]) + (v[1] * v[1])));
  const double tau2 = (m12 * a[0]) + (m22 * a[1]) + (h * v[0] * v[0]);

  const Eigen::VectorXd tau = dynamics.inverseDynamics(q, v, a);
  EXPECT_NEAR(tau[0], tau1, 1e-9);
  EXPECT_NEAR(tau[1], tau2, 1e-9);
  EXPECT_NEAR(dynamics.gravity(q).norm(), 0.0, 1e-12);

  // The joint order of the group is kept, whatever order the model uses
  const RigidBodyDynamics reversed(*env->getSceneGraph(),
                                   env->getState(),
                                   { tesseract::common::JointId("joint_2"), tesseract::common::JointId("joint_1") },
                                   tesseract::common::LinkId("base_link"));
  const Eigen::VectorXd swapped = reversed.inverseDynamics(q.reverse(), v.reverse(), a.reverse());
  EXPECT_NEAR(swapped[0], tau2, 1e-9);
  EXPECT_NEAR(swapped[1], tau1, 1e-9);
}

TEST(RigidBodyDynamicsUnit, inverseDynamicsDerivativesInGroupOrder)  // NOLINT
{
  // Horizontal two-link arm. Order both axes of each partial elbow first, opposite to the model.
  const LinkSpec upper{ 3.0, 0.4, 0.2, 0.9 };
  const LinkSpec forearm{ 1.5, 0.3, 0.05, 0.6 };
  auto env = createEnvironment(arm({ upper, forearm }, "0 0 1", 100));
  auto ids = jointIds(2);
  std::swap(ids[0], ids[1]);
  const RigidBodyDynamics dynamics(*env->getSceneGraph(), env->getState(), ids, tesseract::common::LinkId("base_link"));
  EXPECT_EQ(dynamics.getJointIds(), ids);

  const double elbow = -0.8;
  const double v1 = 1.1;
  const double v2 = -0.7;
  const double a1 = -0.5;
  const double a2 = 2.0;
  const double coupling = forearm.mass * upper.length * forearm.center_of_mass;
  const double h = coupling * std::sin(elbow);
  const double k = coupling * std::cos(elbow);
  const double i2 = forearm.inertia + (forearm.mass * forearm.center_of_mass * forearm.center_of_mass);
  const double i1 = upper.inertia + (upper.mass * upper.center_of_mass * upper.center_of_mass) +
                    (forearm.mass * upper.length * upper.length);
  Eigen::Matrix2d dq, dv, da;
  dq << (k * v1 * v1) - (h * a1), 0, -h * ((2 * a1) + a2) - (k * ((2 * v1 * v2) + (v2 * v2))), 0;
  dv << 0, 2 * h * v1, -2 * h * (v1 + v2), -2 * h * v2;
  da << i2, i2 + k, i2 + k, i1 + i2 + (2 * k);

  const auto [q_partial, v_partial, a_partial] =
      dynamics.inverseDynamicsDerivatives(vec({ elbow, 0.3 }), vec({ v2, v1 }), vec({ a2, a1 }));
  // Relative error for a few dozen double operations on order-one SI quantities.
  constexpr double REL_TOL = 1e-13;
  EXPECT_TRUE(q_partial.isApprox(dq, REL_TOL));
  EXPECT_TRUE(v_partial.isApprox(dv, REL_TOL));
  EXPECT_TRUE(a_partial.isApprox(da, REL_TOL));
}

TEST(RigidBodyDynamicsUnit, independentBranchesHaveBlockDiagonalDerivatives)  // NOLINT
{
  // Two independent pairs of vertical slides. Each outer slide carries both loads.
  std::ostringstream urdf;
  urdf << R"(<robot name="slides" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="false">)"
       << R"(<link name="base_link"/>)";
  std::vector<Payload> payloads;
  for (int i = 1; i <= 4; ++i)
  {
    const bool outer = (i % 2) == 1;
    const std::string parent = outer ? "base_link" : "link_" + std::to_string(i - 1);
    const std::string link = "link_" + std::to_string(i);
    urdf << R"(<link name=")" << link << R"("/><joint name="joint_)" << i << R"(" type="prismatic">)"
         << R"(<parent link=")" << parent << R"("/><child link=")" << link << R"("/><axis xyz="0 0 1"/>)"
         << R"(<limit lower="-1" upper="1" velocity="1" effort="100"/></joint>)";
    payloads.push_back(Payload{ tesseract::common::LinkId(link), outer ? 1.0 : 2.0 });
  }
  urdf << "</robot>";
  tesseract::environment::Environment env;
  ASSERT_TRUE(env.init(urdf.str(), std::make_shared<tesseract::common::GeneralResourceLocator>()));
  const RigidBodyDynamics dynamics = createDynamics(env, 4, payloads);
  const auto zero = Eigen::Vector4d::Zero();
  const auto [dq, dv, da] = dynamics.inverseDynamicsDerivatives(zero, zero, zero);
  Eigen::Matrix4d mass;
  mass << 3, 2, 0, 0, 2, 2, 0, 0, 0, 0, 3, 2, 0, 0, 2, 2;
  // The axes coincide and the integer masses add exactly.
  EXPECT_TRUE(dq.isZero(0));
  EXPECT_TRUE(dv.isZero(0));
  EXPECT_EQ(da, mass);
}

TEST(RigidBodyDynamicsUnit, derivativeInputLengths)  // NOLINT
{
  auto env = createEnvironment(arm({ PENDULUM }, "0 1 0", 100));
  const RigidBodyDynamics dynamics = createDynamics(*env, 1);
  const auto ok = vec({ 0.0 });
  const auto empty = vec({});
  const auto extra = vec({ 0.0, 0.0 });
  EXPECT_THROW(dynamics.inverseDynamicsDerivatives(empty, ok, ok), std::length_error);
  EXPECT_THROW(dynamics.inverseDynamicsDerivatives(ok, extra, ok), std::length_error);
  EXPECT_THROW(dynamics.inverseDynamicsDerivatives(ok, ok, empty), std::length_error);
}

TEST(RigidBodyDynamicsUnit, invalidGroup)  // NOLINT
{
  auto env = createEnvironment(arm({ PENDULUM }, "0 0 1", 100));
  EXPECT_ANY_THROW(RigidBodyDynamics(*env->getSceneGraph(),  // NOLINT
                                     env->getState(),
                                     { tesseract::common::JointId("joint_tool0") },
                                     tesseract::common::LinkId("base_link")));
  EXPECT_ANY_THROW(RigidBodyDynamics(*env->getSceneGraph(),  // NOLINT
                                     env->getState(),
                                     { tesseract::common::JointId("joint_1") },
                                     tesseract::common::LinkId("tool0")));
}

class ToppraTorqueLimitsUnit : public ::testing::Test
{
protected:
  std::string name_{ "ToppraTorqueLimitsUnit" };
  ToppraParameterizationReport report_;

  /** @brief A rest-to-rest move of the pendulum between two angles, through evenly spaced waypoints */
  static CompositeInstruction createProgram(double from, double to)
  {
    tesseract::common::ManipulatorInfo manip("manipulator", "base_link", "tool0");
    CompositeInstruction program;
    program.setManipulatorInfo(manip);
    constexpr int steps = 100;
    for (int i = 0; i <= steps; ++i)
      program.push_back(MoveInstruction(StateWaypoint{ jointIds(1), vec({ from + ((to - from) * i / steps) }) },
                                        MoveInstructionType::FREESPACE,
                                        "profile_name"));
    return program;
  }

  /** @brief A profile that limits only the torque: velocity and acceleration are left far out of reach */
  static std::shared_ptr<ToppraCompositeProfile> createProfile()
  {
    auto profile = std::make_shared<ToppraCompositeProfile>();
    profile->override_limits = true;
    profile->velocity_limits = Eigen::MatrixX2d(1, 2);
    profile->velocity_limits << -1e3, 1e3;
    profile->acceleration_limits = Eigen::MatrixX2d(1, 2);
    profile->acceleration_limits << -1e4, 1e4;
    profile->limit_torque = true;
    return profile;
  }

  /**
   * @brief The duration of the motion, or a negative value if the parameterization fails
   * @param result Receives the parameterized program, if given
   */
  double duration(const tesseract::environment::Environment& env,
                  CompositeInstruction program,
                  const std::shared_ptr<ToppraCompositeProfile>& profile,
                  CompositeInstruction* result = nullptr)
  {
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
    ToppraParameterization solver(name_);
    report_ = solver.computeWithReport(program, env, profiles);
    if (!report_.success)
      return -1;
    EXPECT_LE(report_.worst_limit_ratio, 1.0 + profile->limit_tolerance);
    if (result != nullptr)
      *result = program;
    InstructionsTrajectory trajectory(program);
    return trajectory.getTimeFromStart(trajectory.size() - 1);
  }
};

TEST_F(ToppraTorqueLimitsUnit, horizontalPendulumMatchesBangBang)  // NOLINT
{
  // Without gravity the torque limit is an acceleration limit of torque / inertia
  auto env = createEnvironment(arm({ PENDULUM }, "0 0 1", 10));
  const double acceleration = 10 / pendulumInertia();
  const double expected = 2.0 * std::sqrt(1.0 / acceleration);
  EXPECT_NEAR(duration(*env, createProgram(0, 1), createProfile()), expected, 1e-4 * expected);
  EXPECT_EQ(report_.worst_limit, "joint torque");

  // The scaling factor scales the torque
  auto profile = createProfile();
  profile->max_torque_scaling_factor = 0.25;
  EXPECT_NEAR(duration(*env, createProgram(0, 1), profile), 2.0 * expected, 2e-4 * expected);

  // The limits of the profile replace those of the scene graph
  profile = createProfile();
  profile->torque_limits = vec({ 40 });
  EXPECT_NEAR(duration(*env, createProgram(0, 1), profile), 0.5 * expected, 1e-4 * expected);
}

TEST_F(ToppraTorqueLimitsUnit, coulombFrictionMatchesClosedForm)  // NOLINT
{
  // Friction opposes the motion: it eats into the torque that accelerates and adds to the torque that brakes. With a
  // limit of 10 and friction of 2 the pendulum accelerates at 8 / I and brakes at 12 / I.
  auto env = createEnvironment(arm({ PENDULUM }, "0 0 1", 10));
  auto profile = createProfile();
  profile->coulomb_friction = vec({ 2 });
  const double accelerate = 8 / pendulumInertia();
  const double brake = 12 / pendulumInertia();
  const double peak = std::sqrt(2.0 * 1.0 * accelerate * brake / (accelerate + brake));
  const double expected = (peak / accelerate) + (peak / brake);
  EXPECT_NEAR(duration(*env, createProgram(0, 1), profile), expected, 1e-3 * expected);
}

TEST_F(ToppraTorqueLimitsUnit, viscousFrictionIsKept)  // NOLINT
{
  // The solver keeps room for the viscous torque at the velocity limit, so the motion stays within the torque limit
  auto env = createEnvironment(arm({ PENDULUM }, "0 0 1", 10));
  auto profile = createProfile();
  profile->velocity_limits << -3, 3;
  profile->viscous_friction = vec({ 1 });
  const double with_friction = duration(*env, createProgram(0, 1), profile);
  profile->viscous_friction.resize(0);
  const double without = duration(*env, createProgram(0, 1), profile);
  EXPECT_GT(without, 0);
  EXPECT_GT(with_friction, without);
}

TEST_F(ToppraTorqueLimitsUnit, gravityPendulumKeepsTheLimit)  // NOLINT
{
  // Swinging up against gravity: gravity holds the arm back on the way up and helps it brake. Holding it level takes
  // 9.81 Nm of the 15.
  auto env = createEnvironment(arm({ PENDULUM }, "0 1 0", 15));
  auto program = createProgram(-1.2, 1.2);
  const double swing = duration(*env, program, createProfile());
  EXPECT_GT(swing, 0);
  EXPECT_LE(report_.worst_limit_ratio, 1.0 + 1e-3);
  EXPECT_GE(report_.worst_limit_ratio, 0.99);
  EXPECT_EQ(report_.worst_limit, "joint torque");

  // Gravity takes torque that a horizontal arm has for accelerating
  auto horizontal = createEnvironment(arm({ PENDULUM }, "0 0 1", 15));
  EXPECT_GT(swing, duration(*horizontal, program, createProfile()));

  // Too little torque to hold the arm level: no motion that comes to rest there keeps the limit
  auto weak = createEnvironment(arm({ PENDULUM }, "0 1 0", 9));
  EXPECT_LT(duration(*weak, createProgram(-1.2, 0.0), createProfile()), 0);
}

TEST_F(ToppraTorqueLimitsUnit, payloadSlowsTheMotion)  // NOLINT
{
  auto env = createEnvironment(arm({ PENDULUM }, "0 0 1", 10));
  auto profile = createProfile();
  const double unloaded = duration(*env, createProgram(0, 1), profile);
  profile->payload_mass = 1.0;
  profile->payload_center_of_mass = Eigen::Vector3d(0.0, 0.0, 0.0);
  const double loaded = duration(*env, createProgram(0, 1), profile);

  // The payload at the tool frame, 1 m out, adds 1 kg m^2 to the inertia about the joint
  EXPECT_NEAR(loaded / unloaded, std::sqrt((pendulumInertia() + 1.0) / pendulumInertia()), 1e-4);
}

TEST_F(ToppraTorqueLimitsUnit, invalidSettingsFail)  // NOLINT
{
  // No effort limit in the scene graph and none in the profile
  auto env = createEnvironment(arm({ PENDULUM }, "0 0 1", 0));
  EXPECT_LT(duration(*env, createProgram(0, 1), createProfile()), 0);

  auto valid = createEnvironment(arm({ PENDULUM }, "0 0 1", 10));
  auto profile = createProfile();
  profile->coulomb_friction = vec({ 1, 2 });
  EXPECT_LT(duration(*valid, createProgram(0, 1), profile), 0);

  profile = createProfile();
  profile->max_torque_scaling_factor = 0;
  EXPECT_LT(duration(*valid, createProgram(0, 1), profile), 0);
}

namespace
{
/**
 * @brief The UR10 of example-robot-data: link masses, centres of mass and torque limits from Universal Robots
 * @details The URDF is used as published for Pinocchio. For Tesseract the meshes are dropped, which the dynamics do not
 * use, and the convex-hull attribute Tesseract's parser requires is added.
 */
std::string ur10Urdf() { return std::string(EXAMPLE_ROBOT_DATA_MODEL_DIR) + "/ur_description/urdf/ur10_robot.urdf"; }

std::shared_ptr<tesseract::environment::Environment> createUr10()
{
  std::ifstream file(ur10Urdf());
  std::stringstream buffer;
  buffer << file.rdbuf();
  std::string urdf = buffer.str();
  urdf = std::regex_replace(urdf, std::regex(R"(<visual>[\s\S]*?</visual>|<collision>[\s\S]*?</collision>)"), "");
  urdf = std::regex_replace(
      urdf, std::regex(R"(<robot name="ur10")"), R"(<robot name="ur10" tesseract:make_convex="false")");

  auto env = std::make_shared<tesseract::environment::Environment>();
  const std::string srdf = R"(<robot name="ur10"><group name="manipulator"><chain base_link="base_link" )"
                           R"(tip_link="tool0"/></group></robot>)";
  EXPECT_TRUE(env->init(urdf, srdf, std::make_shared<tesseract::common::GeneralResourceLocator>()));
  return env;
}

std::vector<tesseract::common::JointId> ur10Joints()
{
  return { tesseract::common::JointId("shoulder_pan_joint"), tesseract::common::JointId("shoulder_lift_joint"),
           tesseract::common::JointId("elbow_joint"),        tesseract::common::JointId("wrist_1_joint"),
           tesseract::common::JointId("wrist_2_joint"),      tesseract::common::JointId("wrist_3_joint") };
}

/** @brief Pinocchio's own model of the UR10, parsed from the same URDF: the reference */
pinocchio::Model ur10Reference()
{
  pinocchio::Model model;
  pinocchio::urdf::buildModel(ur10Urdf(), model);
  return model;
}
}  // namespace

TEST(RigidBodyDynamicsUnit, ur10MatchesPinocchiosUrdfParser)  // NOLINT
{
  // The model built from Tesseract's scene graph against the one Pinocchio builds from the URDF itself: six joints with
  // rotated joint frames, fixed links and offset centres of mass
  auto env = createUr10();
  const RigidBodyDynamics dynamics(
      *env->getSceneGraph(), env->getState(), ur10Joints(), tesseract::common::LinkId("base_link"));
  pinocchio::Model reference = ur10Reference();
  pinocchio::Data data(reference);
  ASSERT_EQ(reference.nv, 6);

  // A fixed seed on purpose: the same states every run
  std::mt19937 generator(42);  // NOLINT(bugprone-random-generator-seed)
  std::uniform_real_distribution<double> uniform(-2.0, 2.0);
  const auto random = [&]() {
    Eigen::VectorXd v(6);
    for (Eigen::Index j = 0; j < 6; ++j)
      v[j] = uniform(generator);
    return v;
  };
  for (int n = 0; n < 20; ++n)
  {
    const Eigen::VectorXd q = random();
    const Eigen::VectorXd v = random();
    const Eigen::VectorXd a = random();
    const Eigen::VectorXd expected = pinocchio::rnea(reference, data, q, v, a);
    EXPECT_LT((dynamics.inverseDynamics(q, v, a) - expected).cwiseAbs().maxCoeff(), 1e-9 * (1.0 + expected.norm()));
    const Eigen::VectorXd gravity = pinocchio::computeGeneralizedGravity(reference, data, q);
    EXPECT_LT((dynamics.gravity(q) - gravity).cwiseAbs().maxCoeff(), 1e-9 * (1.0 + gravity.norm()));
  }
}

TEST_F(ToppraTorqueLimitsUnit, ur10KeepsItsTorqueLimits)  // NOLINT
{
  // Lifting the arm out of a hanging pose to a stretched one, against gravity, with the torque limits of the URDF.
  // Velocity limits as published, acceleration left far out of reach: torque limits the accelerating and braking,
  // velocity the stretch in between.
  auto env = createUr10();
  Eigen::VectorXd start(6);
  Eigen::VectorXd goal(6);
  start << 0.0, -2.8, 0.5, -1.0, 1.0, 0.0;
  goal << 1.5, -0.2, -0.6, -2.0, -0.5, 1.0;

  tesseract::common::ManipulatorInfo manip("manipulator", "base_link", "tool0");
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  constexpr int steps = 200;
  for (int i = 0; i <= steps; ++i)
    program.push_back(MoveInstruction(StateWaypoint{ ur10Joints(), start + ((goal - start) * i / steps) },
                                      MoveInstructionType::FREESPACE,
                                      "profile_name"));

  auto profile = std::make_shared<ToppraCompositeProfile>();
  profile->override_limits = true;
  Eigen::VectorXd velocity(6);
  velocity << 2.16, 2.16, 3.15, 3.2, 3.2, 3.2;
  profile->velocity_limits = Eigen::MatrixX2d(6, 2);
  profile->velocity_limits << -velocity, velocity;
  profile->acceleration_limits = Eigen::MatrixX2d(6, 2);
  profile->acceleration_limits.col(0).setConstant(-1e3);
  profile->acceleration_limits.col(1).setConstant(1e3);
  profile->limit_torque = true;

  CompositeInstruction unloaded_program;
  const double unloaded = duration(*env, program, profile, &unloaded_program);
  ASSERT_GT(unloaded, 0);

  // Checked independently: the torque at every waypoint, from Pinocchio's own model of the URDF. The waypoint
  // acceleration averages the two neighbouring grid intervals, hence the margin.
  pinocchio::Model reference = ur10Reference();
  pinocchio::Data data(reference);
  const Eigen::VectorXd effort = reference.upperEffortLimit;
  InstructionsTrajectory trajectory(unloaded_program);
  double worst{ 0 };
  for (Eigen::Index i = 0; i < trajectory.size(); ++i)
  {
    const Eigen::VectorXd tau = pinocchio::rnea(
        reference, data, trajectory.getPosition(i), trajectory.getVelocity(i), trajectory.getAcceleration(i));
    worst = std::max(worst, tau.cwiseQuotient(effort).cwiseAbs().maxCoeff());
  }
  EXPECT_LE(worst, 1.02);
  EXPECT_GE(worst, 0.95);

  // The rated payload, 10 kg at the tool flange, slows the motion and is kept within the limits as well
  profile->payload_mass = 10.0;
  const double loaded = duration(*env, program, profile);
  EXPECT_GT(loaded, unloaded);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
