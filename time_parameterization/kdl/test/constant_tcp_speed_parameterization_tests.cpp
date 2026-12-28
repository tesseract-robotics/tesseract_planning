/**
 * @copyright Copyright (c) 2025, Southwest Research Institute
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
#include <kdl/velocityprofile_trap.hpp>
#include <tesseract/common/logging.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/environment/environment.h>
#include <tesseract/environment/commands/add_kinematics_information_command.h>
#include <tesseract/environment/commands/add_link_command.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract/srdf/kinematics_information.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/time_parameterization/kdl/cereal_serialization.h>
#include <tesseract/time_parameterization/kdl/constant_tcp_speed_parameterization.h>
#include <tesseract/time_parameterization/kdl/constant_tcp_speed_parameterization_profiles.h>
#include <tesseract/time_parameterization/kdl/relative_tcp_kinematics.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>

namespace tesseract::time_parameterization
{
double timeAtDistance(double s, double s_total, double max_vel, double max_acc);
}  // namespace tesseract::time_parameterization

using namespace tesseract::time_parameterization;
using namespace tesseract::command_language;

// Initialize one-joint, straight-line trajectory
CompositeInstruction createStraightTrajectory(double max = 2.0)
{
  const int num = 10;

  std::vector<tesseract::common::JointId> joint_ids = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"
  };

  CompositeInstruction program;
  for (int i = 0; i < num; i++)
  {
    StateWaypoint swp{ joint_ids, Eigen::VectorXd::Zero(6) };
    swp.getPosition()[0] = i * max / num;
    program.push_back(MoveInstruction(swp, MoveInstructionType::FREESPACE));
  }

  // leave final velocity/acceleration unset
  StateWaypoint swp{ joint_ids, Eigen::VectorXd::Zero(6) };
  swp.getPosition()[0] = max;
  program.push_back(MoveInstruction(swp, MoveInstructionType::FREESPACE));

  return program;
}

bool checkForVelocityAndAcceleration(const CompositeInstruction& program)
{
  for (const auto& i : program)
  {
    const auto& swp = i.as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    if (swp.getVelocity().size() == 0 || swp.getAcceleration().size() == 0)
      return false;
  }

  return true;
}

/** @brief Central difference step along a joint velocity direction [s]: truncation O(h^2) ~ 1e-12, rounding ~ 1e-10 */
constexpr double FD_STEP = 1e-6;

/** @brief Agreement of task-space quantities with their central difference [m/s, rad/s, m/s^2, rad/s^2] */
constexpr double FD_TOL = 1e-6;

/** @brief Agreement of poses and Jacobians computed analytically by different code paths [m, rad, -] */
constexpr double JACOBIAN_TOL = 1e-9;

/** @brief Waypoint time agreement [s]: the final time is pinned to the closed-form profile duration */
constexpr double TIME_TOL = 1e-9;

/** @brief Pose of the TCP relative to the working frame, from the joint group's forward kinematics */
Eigen::Isometry3d relativeTCPPose(const tesseract::kinematics::JointGroup& jg,
                                  const Eigen::VectorXd& q,
                                  const tesseract::common::LinkId& working_frame,
                                  const tesseract::common::LinkId& tcp_frame,
                                  const Eigen::Isometry3d& tcp_offset)
{
  const tesseract::common::LinkIdTransformMap transforms = jg.calcFwdKin(q);
  return transforms.at(working_frame).inverse() * transforms.at(tcp_frame) * tcp_offset;
}

/**
 * @brief Twist of the TCP relative to the working frame, expressed in the working frame, by central difference of the
 * relative pose along q_dot
 */
Eigen::Matrix<double, 6, 1> finiteDifferenceTwist(const tesseract::kinematics::JointGroup& jg,
                                                  const Eigen::VectorXd& q,
                                                  const Eigen::VectorXd& q_dot,
                                                  const tesseract::common::LinkId& working_frame,
                                                  const tesseract::common::LinkId& tcp_frame,
                                                  const Eigen::Isometry3d& tcp_offset)
{
  const Eigen::Isometry3d plus = relativeTCPPose(jg, q + FD_STEP * q_dot, working_frame, tcp_frame, tcp_offset);
  const Eigen::Isometry3d minus = relativeTCPPose(jg, q - FD_STEP * q_dot, working_frame, tcp_frame, tcp_offset);
  const Eigen::AngleAxisd delta_rot(plus.linear() * minus.linear().transpose());

  Eigen::Matrix<double, 6, 1> twist;
  twist.head<3>() = (plus.translation() - minus.translation()) / (2.0 * FD_STEP);
  twist.tail<3>() = delta_rot.angle() * delta_rot.axis() / (2.0 * FD_STEP);
  return twist;
}

/** @brief Index of a joint in a joint group's joint order */
Eigen::Index jointIndex(const tesseract::kinematics::JointGroup& jg, const std::string& joint_name)
{
  const auto& ids = jg.getJointIds();
  const auto it = std::find(ids.begin(), ids.end(), tesseract::common::JointId(joint_name));
  if (it == ids.end())
    throw std::runtime_error("Joint '" + joint_name + "' is not in joint group '" + jg.getName() + "'");
  return static_cast<Eigen::Index>(std::distance(ids.begin(), it));
}

/** @brief A non-singular configuration of the ABB IRB2400 arm, written into a joint group's joint vector */
Eigen::VectorXd irb2400Configuration(const tesseract::kinematics::JointGroup& jg)
{
  Eigen::VectorXd q = Eigen::VectorXd::Zero(jg.numJoints());
  q[jointIndex(jg, "joint_1")] = 0.1;
  q[jointIndex(jg, "joint_2")] = 0.3;
  q[jointIndex(jg, "joint_3")] = -0.2;
  q[jointIndex(jg, "joint_4")] = 0.2;
  q[jointIndex(jg, "joint_5")] = 0.5;
  q[jointIndex(jg, "joint_6")] = -0.3;
  return q;
}

/** @brief A program that sweeps one joint linearly from start to end in num_segments steps, all others fixed at q0 */
CompositeInstruction createJointSweep(const tesseract::kinematics::JointGroup& jg,
                                      const Eigen::VectorXd& q0,
                                      const std::string& joint_name,
                                      double start,
                                      double end,
                                      int num_segments)
{
  const Eigen::Index idx = jointIndex(jg, joint_name);
  CompositeInstruction program;
  for (int k = 0; k <= num_segments; ++k)
  {
    StateWaypoint swp{ jg.getJointIds(), q0 };
    swp.getPosition()[idx] = start + (end - start) * k / num_segments;
    program.push_back(MoveInstruction(swp, MoveInstructionType::FREESPACE));
  }
  return program;
}

std::shared_ptr<ConstantTCPSpeedParameterizationCompositeProfile>
createProfile(double trans_vel, double rot_vel, double trans_acc, double rot_acc)
{
  auto profile = std::make_shared<ConstantTCPSpeedParameterizationCompositeProfile>();
  profile->max_translational_velocity = trans_vel;
  profile->max_rotational_velocity = rot_vel;
  profile->max_translational_acceleration = trans_acc;
  profile->max_rotational_acceleration = rot_acc;
  profile->max_velocity_scaling_factor = 1.0;
  profile->max_acceleration_scaling_factor = 1.0;
  return profile;
}

/** @brief Closed-form duration of a rest-to-rest trapezoidal (or triangular) profile over path length s_total */
double trapezoidDuration(double s_total, double max_vel, double max_acc)
{
  if (s_total >= max_vel * max_vel / max_acc)
    return (s_total / max_vel) + (max_vel / max_acc);

  return 2.0 * std::sqrt(s_total / max_acc);
}

const StateWaypointPoly& stateAt(const CompositeInstruction& program, std::size_t i)
{
  return program.at(i).as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
}

/** @brief True if the waypoint time lies strictly inside the constant velocity phase of the trapezoid */
bool isCruising(double t, double t_final, double max_vel, double max_acc)
{
  const double t_acc = max_vel / max_acc;
  return (t > t_acc + TIME_TOL) && (t < t_final - t_acc - TIME_TOL);
}

/** @brief The ABB IRB2400 next to a two axis linear positioner, with the group full_manipulator spanning both */
std::shared_ptr<tesseract::environment::Environment> createPositionerEnvironment()
{
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  auto env = std::make_shared<tesseract::environment::Environment>();
  const std::filesystem::path urdf_path(
      locator->locateResource("package://tesseract/support/urdf/abb_irb2400_external_positioner.urdf")->getFilePath());
  const std::filesystem::path srdf_path(
      locator->locateResource("package://tesseract/support/urdf/abb_irb2400_external_positioner.srdf")->getFilePath());
  if (!env->init(urdf_path, srdf_path, locator))
    throw std::runtime_error("Failed to initialize the positioner environment");

  return env;
}

/** @brief Joint group of the turntable added by addTurntable() */
const std::string TURNTABLE_GROUP{ "table_manipulator" };

/**
 * @brief Add a turntable link "table" next to the ABB IRB2400, on a revolute joint about z, and a joint group of the
 * arm and the table. The table joint is listed last, while it is the first joint on the chain from the table to the
 * TCP.
 */
void addTurntable(tesseract::environment::Environment& env)
{
  tesseract::scene_graph::Link table("table");
  tesseract::scene_graph::Joint table_joint("table_joint");
  table_joint.type = tesseract::scene_graph::JointType::REVOLUTE;
  table_joint.axis = Eigen::Vector3d::UnitZ();
  table_joint.parent_link_id = "base_link";
  table_joint.child_link_id = "table";
  table_joint.parent_to_joint_origin_transform.translation() = Eigen::Vector3d(1.2, 0.0, 0.0);
  table_joint.limits = std::make_shared<tesseract::scene_graph::JointLimits>(-M_PI, M_PI, 0.0, 1.0, 1.0, 1.0);
  if (!env.applyCommand(std::make_shared<tesseract::environment::AddLinkCommand>(table, table_joint)))
    throw std::runtime_error("Failed to add the turntable");

  tesseract::srdf::KinematicsInformation kin_info;
  kin_info.addJointGroup(TURNTABLE_GROUP,
                         { tesseract::common::JointId("joint_1"),
                           tesseract::common::JointId("joint_2"),
                           tesseract::common::JointId("joint_3"),
                           tesseract::common::JointId("joint_4"),
                           tesseract::common::JointId("joint_5"),
                           tesseract::common::JointId("joint_6"),
                           tesseract::common::JointId("table_joint") });
  if (!env.applyCommand(std::make_shared<tesseract::environment::AddKinematicsInformationCommand>(kin_info)))
    throw std::runtime_error("Failed to add the turntable joint group");
}

/** @brief Floating joint of the "fixture" link added by addFloatingFrames(), a child of base_link */
const std::string FIXTURE_JOINT{ "fixture_joint" };

/** @brief Floating joint of the "tool_tip" link added by addFloatingFrames(), a child of tool0 */
const std::string TOOL_TIP_JOINT{ "tool_tip_joint" };

/** @brief Add a link on a floating joint, with an identity joint origin */
void addFloatingLink(tesseract::environment::Environment& env,
                     const std::string& link_name,
                     const std::string& joint_name,
                     const std::string& parent_link)
{
  tesseract::scene_graph::Link link(link_name);
  tesseract::scene_graph::Joint joint(joint_name);
  joint.type = tesseract::scene_graph::JointType::FLOATING;
  joint.parent_link_id = tesseract::common::LinkId(parent_link);
  joint.child_link_id = tesseract::common::LinkId(link_name);
  if (!env.applyCommand(std::make_shared<tesseract::environment::AddLinkCommand>(link, joint)))
    throw std::runtime_error("Failed to add the floating link '" + link_name + "'");
}

/**
 * @brief Add a "fixture" link on a floating joint under base_link and a "tool_tip" link on a floating joint under
 * tool0, and set both floating joints to non-identity transforms. The chain from the fixture to the tool tip runs up
 * through the reversed fixture joint and down through the tool tip joint.
 */
void addFloatingFrames(tesseract::environment::Environment& env)
{
  addFloatingLink(env, "fixture", FIXTURE_JOINT, "base_link");
  addFloatingLink(env, "tool_tip", TOOL_TIP_JOINT, "tool0");

  Eigen::Isometry3d fixture_pose = Eigen::Isometry3d::Identity();
  fixture_pose.translation() = Eigen::Vector3d(1.1, -0.4, 0.2);
  fixture_pose.linear() = Eigen::AngleAxisd(0.6, Eigen::Vector3d(0.2, -1.0, 0.5).normalized()).toRotationMatrix();

  Eigen::Isometry3d tool_tip_pose = Eigen::Isometry3d::Identity();
  tool_tip_pose.translation() = Eigen::Vector3d(-0.02, 0.07, 0.15);
  tool_tip_pose.linear() = Eigen::AngleAxisd(-0.3, Eigen::Vector3d(1.0, 0.4, -0.2).normalized()).toRotationMatrix();

  env.setState(tesseract::common::JointIdTransformMap{
      { tesseract::common::JointId(FIXTURE_JOINT), fixture_pose },
      { tesseract::common::JointId(TOOL_TIP_JOINT), tool_tip_pose },
  });
}

/** @brief A link on a revolute or prismatic joint that mimics another joint: value = multiplier * leader + offset */
struct MimicLink
{
  std::string link;
  std::string joint;
  std::string parent_link;
  tesseract::scene_graph::JointType type;
  Eigen::Vector3d axis;
  Eigen::Vector3d origin;
  std::string leader;
  double multiplier;
  double offset;
};

void addMimicLink(tesseract::environment::Environment& env, const MimicLink& spec)
{
  tesseract::scene_graph::Link link(spec.link);
  tesseract::scene_graph::Joint joint(spec.joint);
  joint.type = spec.type;
  joint.axis = spec.axis.normalized();
  joint.parent_link_id = tesseract::common::LinkId(spec.parent_link);
  joint.child_link_id = tesseract::common::LinkId(spec.link);
  joint.parent_to_joint_origin_transform.translation() = spec.origin;
  joint.limits = std::make_shared<tesseract::scene_graph::JointLimits>(-M_PI, M_PI, 0.0, 1.0, 1.0, 1.0);
  joint.mimic = std::make_shared<tesseract::scene_graph::JointMimic>(
      spec.offset, spec.multiplier, tesseract::common::JointId(spec.leader));
  if (!env.applyCommand(std::make_shared<tesseract::environment::AddLinkCommand>(link, joint)))
    throw std::runtime_error("Failed to add the mimic link '" + spec.link + "'");
}

/** @brief Revolute "finger" joint under tool0 that mimics joint_6 [rad/rad, rad] */
const MimicLink FINGER{ "finger",
                        "finger_joint",
                        "tool0",
                        tesseract::scene_graph::JointType::REVOLUTE,
                        Eigen::Vector3d(0.3, 1.0, -0.2),
                        Eigen::Vector3d(0.0, 0.0, 0.1),
                        "joint_6",
                        -0.7,
                        0.25 };

/** @brief Prismatic "finger_tip" joint under the finger that mimics the finger joint [m/rad, m] */
const MimicLink FINGER_TIP{ "finger_tip",
                            "finger_tip_joint",
                            "finger",
                            tesseract::scene_graph::JointType::PRISMATIC,
                            Eigen::Vector3d(0.2, -0.1, 1.0),
                            Eigen::Vector3d(0.02, 0.0, 0.05),
                            "finger_joint",
                            0.5,
                            -0.03 };

/** @brief State value of the finger joint added by addMimicFingers() [rad] */
constexpr double FINGER_STATE = 0.9;

/** @brief State value of the finger tip joint added by addMimicFingers() [m] */
constexpr double FINGER_TIP_STATE = 0.04;

/**
 * @brief Add the finger, which mimics joint_6, and the finger tip, which mimics the finger, so the finger tip follows
 * joint_6 through two mimic relations. The state puts both mimic joints at values the mimic relations contradict.
 */
void addMimicFingers(tesseract::environment::Environment& env)
{
  addMimicLink(env, FINGER);
  addMimicLink(env, FINGER_TIP);
  env.setState({ { tesseract::common::JointId(FINGER.joint), FINGER_STATE },
                 { tesseract::common::JointId(FINGER_TIP.joint), FINGER_TIP_STATE } });
}

/** @brief Twist of the TCP relative to the working frame for joint positions and velocities in group order */
using TwistFunction = std::function<Eigen::Matrix<double, 6, 1>(const Eigen::VectorXd&, const Eigen::VectorXd&)>;

/**
 * @brief Length of a circular arc over the length of its chord
 * @param angle The angle of the arc [rad], not zero
 */
double arcOverChord(double angle) { return 0.5 * angle / std::sin(0.5 * angle); }

/**
 * @brief Check the speed of the TCP relative to the working frame at every waypoint in the cruise phase of the profile,
 * with the twist along the waypoint velocity
 * @details The program must sweep a single revolute joint, so the TCP moves on a circle. The profile moves along the
 * chords at max_vel, and the joint covers the arc in the same time.
 */
void checkCruisingSpeed(const CompositeInstruction& program,
                        const TwistFunction& twist_at,
                        double max_vel,
                        double max_acc)
{
  const double t_final = stateAt(program, program.size() - 1).getTime();
  std::size_t num_cruising = 0;
  for (std::size_t i = 0; i < program.size(); ++i)
  {
    const auto& swp = stateAt(program, i);
    if (!isCruising(swp.getTime(), t_final, max_vel, max_acc))
      continue;

    ++num_cruising;
    SCOPED_TRACE("waypoint " + std::to_string(i));
    const Eigen::Matrix<double, 6, 1> twist = twist_at(swp.getPosition(), swp.getVelocity());
    const double step = (swp.getPosition() - stateAt(program, i - 1).getPosition()).norm();
    EXPECT_NEAR(twist.head<3>().norm(), max_vel * arcOverChord(step), FD_TOL);
  }
  EXPECT_GT(num_cruising, 0);
}

/** @brief checkCruisingSpeed with a central difference of the joint group's forward kinematics */
void checkCruisingSpeed(const CompositeInstruction& program,
                        const tesseract::kinematics::JointGroup& jg,
                        const tesseract::common::ManipulatorInfo& manip,
                        double max_vel,
                        double max_acc)
{
  checkCruisingSpeed(
      program,
      [&](const Eigen::VectorXd& q, const Eigen::VectorXd& q_dot) {
        return finiteDifferenceTwist(jg, q, q_dot, manip.working_frame, manip.tcp_frame, Eigen::Isometry3d::Identity());
      },
      max_vel,
      max_acc);
}

/**
 * @brief Whether the joint group can compute the Jacobian of the TCP frame. Its state solver only has Jacobians for
 * links that a group joint moves, so not for a TCP frame that is static in the group while the working frame moves.
 */
enum class GroupJacobian
{
  AVAILABLE,
  TCP_FRAME_STATIC
};

/**
 * @brief Check RelativeTCPKinematics against the joint group: the pose against forward kinematics, the Jacobian
 * against the joint group's Jacobian between two links (if available) and against central differences of the pose,
 * and J_dot * q_dot against a central difference of the Jacobian along q_dot
 */
void checkRelativeTCPKinematics(const tesseract::environment::Environment& env,
                                const tesseract::kinematics::JointGroup& jg,
                                const tesseract::common::LinkId& working_frame,
                                const tesseract::common::LinkId& tcp_frame,
                                const Eigen::Isometry3d& tcp_offset,
                                const Eigen::VectorXd& q,
                                const Eigen::VectorXd& q_dot,
                                GroupJacobian group_jacobian = GroupJacobian::AVAILABLE)
{
  RelativeTCPKinematics kin = RelativeTCPKinematics::build(env, jg.getJointIds(), working_frame, tcp_frame, tcp_offset);
  ASSERT_EQ(kin.numJoints(), jg.numJoints());

  const Eigen::Isometry3d expected_pose = relativeTCPPose(jg, q, working_frame, tcp_frame, tcp_offset);
  EXPECT_TRUE(kin.calcPose(q).isApprox(expected_pose, JACOBIAN_TOL));

  const Eigen::MatrixXd jac = kin.calcJacobian(q);
  ASSERT_EQ(jac.rows(), 6);
  ASSERT_EQ(jac.cols(), jg.numJoints());

  if (group_jacobian == GroupJacobian::AVAILABLE)
  {
    const Eigen::MatrixXd tesseract_jac = jg.calcJacobian(q, working_frame, tcp_frame, tcp_offset.translation());
    EXPECT_TRUE(jac.isApprox(tesseract_jac, JACOBIAN_TOL)) << "chain:\n" << jac << "\njoint group:\n" << tesseract_jac;
  }

  for (Eigen::Index i = 0; i < jg.numJoints(); ++i)
  {
    SCOPED_TRACE("joint " + jg.getJointIds()[static_cast<std::size_t>(i)].name());
    const Eigen::VectorXd unit = Eigen::VectorXd::Unit(jg.numJoints(), i);
    const Eigen::Matrix<double, 6, 1> fd_col = finiteDifferenceTwist(jg, q, unit, working_frame, tcp_frame, tcp_offset);
    EXPECT_LT((jac.col(i) - fd_col).norm(), FD_TOL)
        << "chain: " << jac.col(i).transpose() << "\nfinite difference: " << fd_col.transpose();
  }

  const Eigen::MatrixXd jac_plus = kin.calcJacobian(q + FD_STEP * q_dot);
  const Eigen::MatrixXd jac_minus = kin.calcJacobian(q - FD_STEP * q_dot);
  const Eigen::VectorXd fd_jac_dot_q_dot = (jac_plus - jac_minus) * q_dot / (2.0 * FD_STEP);
  const Eigen::VectorXd jac_dot_q_dot = kin.calcJacobianDotQDot(q, q_dot);
  EXPECT_LT((jac_dot_q_dot - fd_jac_dot_q_dot).norm(), FD_TOL)
      << "chain: " << jac_dot_q_dot.transpose() << "\nfinite difference: " << fd_jac_dot_q_dot.transpose();
}

/** @brief A TCP offset with both translation and rotation */
Eigen::Isometry3d skewedTCPOffset()
{
  Eigen::Isometry3d tcp_offset = Eigen::Isometry3d::Identity();
  tcp_offset.translation() = Eigen::Vector3d(0.1, 0.05, 0.3);
  tcp_offset.linear() = Eigen::AngleAxisd(0.4, Eigen::Vector3d(1.0, 2.0, 3.0).normalized()).toRotationMatrix();
  return tcp_offset;
}

/** @brief Deterministic joint velocities that move every joint, distinct per joint */
Eigen::VectorXd allJointsVelocity(Eigen::Index num_joints)
{
  Eigen::VectorXd q_dot(num_joints);
  for (Eigen::Index i = 0; i < num_joints; ++i)
    q_dot[i] = 0.3 - (0.11 * static_cast<double>(i));
  return q_dot;
}

class ConstantTCPSpeedParameterizationUnit : public ::testing::Test
{
protected:
  std::string name_{ "ConstantTCPSpeedParameterizationUnit" };
  tesseract::common::GeneralResourceLocator::Ptr locator_;
  tesseract::environment::Environment::Ptr env_;
  tesseract::common::ManipulatorInfo manip_;

  void SetUp() override
  {
    locator_ = std::make_shared<tesseract::common::GeneralResourceLocator>();
    auto env = std::make_shared<tesseract::environment::Environment>();

    std::filesystem::path urdf_path(
        locator_->locateResource("package://tesseract/support/urdf/abb_irb2400.urdf")->getFilePath());
    std::filesystem::path srdf_path(
        locator_->locateResource("package://tesseract/support/urdf/abb_irb2400.srdf")->getFilePath());
    EXPECT_TRUE(env->init(urdf_path, srdf_path, locator_));
    env_ = env;

    manip_.manipulator = "manipulator";
    manip_.working_frame = "base_link";
    manip_.tcp_frame = "tool0";
  }
};

TEST_F(ConstantTCPSpeedParameterizationUnit, profileConstructor)  // NOLINT
{
  ConstantTCPSpeedParameterizationCompositeProfile profile(3, 5, 7, 9, 11, 13);
  EXPECT_NEAR(profile.max_translational_velocity, 3, 1e-6);
  EXPECT_NEAR(profile.max_rotational_velocity, 5, 1e-6);
  EXPECT_NEAR(profile.max_translational_acceleration, 7, 1e-6);
  EXPECT_NEAR(profile.max_rotational_acceleration, 9, 1e-6);
  EXPECT_NEAR(profile.max_velocity_scaling_factor, 11, 1e-6);
  EXPECT_NEAR(profile.max_acceleration_scaling_factor, 13, 1e-6);
}

TEST_F(ConstantTCPSpeedParameterizationUnit, ConstantTCPSpeedParameterizationTest)  // NOLINT
{
  CompositeInstruction program = createStraightTrajectory();
  program.setManipulatorInfo(manip_);

  {
    // Profile
    auto profile = std::make_shared<ConstantTCPSpeedParameterizationCompositeProfile>();
    profile->max_translational_velocity = 0.5;
    profile->max_rotational_velocity = 0.5;
    profile->max_translational_acceleration = 0.5;
    profile->max_rotational_acceleration = 0.5;
    profile->max_velocity_scaling_factor = 1.0;
    profile->max_acceleration_scaling_factor = 1.0;

    // Serialization
    tesseract::common::testSerializationDerivedClass<tesseract::common::Profile,
                                                     ConstantTCPSpeedParameterizationCompositeProfile>(profile,
                                                                                                       "ConstantTCPSpee"
                                                                                                       "d"
                                                                                                       "Parameterizatio"
                                                                                                       "n"
                                                                                                       "Test");

    // Profile Dictionary
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);

    // Solve
    ConstantTCPSpeedParameterization time_parameterization(name_);
    EXPECT_EQ(time_parameterization.getName(), name_);
    EXPECT_TRUE(time_parameterization.compute(program, *env_, profiles));
    EXPECT_TRUE(checkForVelocityAndAcceleration(program));
    ASSERT_LT(program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime(), 5.001);

    // Error
    std::string empty_name;
    EXPECT_ANY_THROW(ConstantTCPSpeedParameterization(std::move(empty_name)));  // NOLINT
  }

  {
    // Profile
    auto profile = std::make_shared<ConstantTCPSpeedParameterizationCompositeProfile>();
    profile->max_translational_velocity = 1.0;
    profile->max_rotational_velocity = 0.5;
    profile->max_translational_acceleration = 0.5;
    profile->max_rotational_acceleration = 0.5;
    profile->max_velocity_scaling_factor = 1.0;
    profile->max_acceleration_scaling_factor = 1.0;

    // Profile Dictionary
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);

    // Solve
    ConstantTCPSpeedParameterization time_parameterization(name_);
    EXPECT_TRUE(time_parameterization.compute(program, *env_, profiles));
    EXPECT_TRUE(checkForVelocityAndAcceleration(program));
    // At a tool radius of 0.94 m each 0.2 rad step has a chord shorter than 0.2 m, so the angular limits bind.
    // Turning 2 rad from rest to rest takes angle / speed + speed / acceleration = 2 / 0.5 + 0.5 / 0.5 = 5 s.
    ASSERT_NEAR(stateAt(program, program.size() - 1).getTime(), 5.0, TIME_TOL);
  }
}

TEST_F(ConstantTCPSpeedParameterizationUnit, ShortPathTriangularProfile)  // NOLINT
{
  // A 0.05 rad sweep of joint_1 moves the TCP a few centimeters, far less than the v^2 / a = 2.0 needed to reach max
  // velocity, so the profile is triangular
  CompositeInstruction program = createStraightTrajectory(0.05);
  program.setManipulatorInfo(manip_);

  auto profile = std::make_shared<ConstantTCPSpeedParameterizationCompositeProfile>();
  profile->max_translational_velocity = 1.0;
  profile->max_rotational_velocity = 0.5;
  profile->max_translational_acceleration = 0.5;
  profile->max_rotational_acceleration = 0.5;
  profile->max_velocity_scaling_factor = 1.0;
  profile->max_acceleration_scaling_factor = 1.0;

  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);

  ConstantTCPSpeedParameterization time_parameterization(name_);
  ASSERT_TRUE(time_parameterization.compute(program, *env_, profiles));
  ASSERT_TRUE(checkForVelocityAndAcceleration(program));

  std::vector<double> times;
  for (const auto& instr : program)
    times.push_back(instr.as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getTime());

  const auto& first_wp = program.front().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
  const auto& last_wp = program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();

  // Rest to rest
  EXPECT_NEAR(first_wp.getVelocity().norm(), 0.0, 1e-9);
  EXPECT_NEAR(last_wp.getVelocity().norm(), 0.0, 1e-9);
  EXPECT_GT(times.back(), 0.0);

  // The waypoints are evenly spaced along the path and the profile is symmetric, so t(s) + t(s_total - s) must equal
  // the duration. This only holds if the waypoint times follow the triangular profile that KDL samples velocities from.
  const std::size_t n = times.size() - 1;
  for (std::size_t k = 0; k <= n; ++k)
  {
    EXPECT_NEAR(times[k] + times[n - k], times.back(), 1e-6) << "k = " << k;
    if (k > 0)
    {
      EXPECT_GT(times[k], times[k - 1]) << "k = " << k;
    }
  }

  // The interior waypoints must be moving: the TCP does not stop until the end of the profile
  for (std::size_t k = 1; k < n; ++k)
  {
    const auto& wp = program.at(k).as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    EXPECT_GT(std::abs(wp.getVelocity()[0]), 1e-6) << "k = " << k;
  }
}

TEST_F(ConstantTCPSpeedParameterizationUnit, ZeroLengthPath)  // NOLINT
{
  std::vector<tesseract::common::JointId> joint_ids = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"
  };

  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, std::make_shared<ConstantTCPSpeedParameterizationCompositeProfile>());
  ConstantTCPSpeedParameterization time_parameterization(name_);

  // A single waypoint, and several waypoints at the same pose
  for (const int num : { 1, 3 })
  {
    SCOPED_TRACE(num);

    CompositeInstruction program;
    for (int i = 0; i < num; ++i)
    {
      StateWaypoint swp{ joint_ids, Eigen::VectorXd::Zero(6) };
      program.push_back(MoveInstruction(swp, MoveInstructionType::FREESPACE));
    }
    program.setManipulatorInfo(manip_);

    EXPECT_TRUE(time_parameterization.compute(program, *env_, profiles));
    ASSERT_TRUE(checkForVelocityAndAcceleration(program));
    for (const auto& instr : program)
    {
      const auto& swp = instr.as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
      EXPECT_TRUE(swp.getVelocity().isZero());
      EXPECT_TRUE(swp.getAcceleration().isZero());
      EXPECT_DOUBLE_EQ(swp.getTime(), 0.0);
    }
  }
}

TEST(ConstantTCPSpeedParameterizationWorkingFrame, ExternalPositionerTranslates)  // NOLINT
{
  // The arm holds still while the positioner carrying the working frame translates 0.5 m along its x axis. In the
  // world the TCP does not move, but relative to the working frame it travels 0.5 m in a straight line, and that is
  // the speed the parameterization has to hold.
  auto env = createPositionerEnvironment();

  const std::string name{ "ConstantTCPSpeedParameterizationWorkingFrame" };
  const tesseract::common::ManipulatorInfo manip("full_manipulator", "positioner_tool0", "tool0");
  auto jg = env->getJointGroup(manip.manipulator);
  ASSERT_EQ(jg->numJoints(), 8);

  const double travel = 0.5;
  const int num_segments = 10;
  const Eigen::VectorXd q0 = irb2400Configuration(*jg);
  CompositeInstruction program =
      createJointSweep(*jg, q0, "positioner_joint_2", -0.5 * travel, 0.5 * travel, num_segments);
  program.setManipulatorInfo(manip);

  const double max_vel = 0.1;
  const double max_acc = 0.5;
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name, DEFAULT_PROFILE_KEY, createProfile(max_vel, 1.0, max_acc, 5.0));

  ConstantTCPSpeedParameterization time_parameterization(name);
  ASSERT_TRUE(time_parameterization.compute(program, *env, profiles));
  ASSERT_TRUE(checkForVelocityAndAcceleration(program));

  const double t_final = stateAt(program, program.size() - 1).getTime();
  EXPECT_NEAR(t_final, timeAtDistance(travel, travel, max_vel, max_acc), TIME_TOL);
  EXPECT_NEAR(t_final, trapezoidDuration(travel, max_vel, max_acc), TIME_TOL);

  std::size_t num_cruising = 0;
  for (std::size_t i = 0; i < program.size(); ++i)
  {
    const auto& swp = stateAt(program, i);
    if (!isCruising(swp.getTime(), t_final, max_vel, max_acc))
      continue;

    ++num_cruising;
    SCOPED_TRACE("waypoint " + std::to_string(i));
    const Eigen::Matrix<double, 6, 1> twist = finiteDifferenceTwist(
        *jg, swp.getPosition(), swp.getVelocity(), manip.working_frame, manip.tcp_frame, Eigen::Isometry3d::Identity());

    // The positioner moves +x, so the TCP moves -x relative to it, at the commanded speed and without rotating
    EXPECT_NEAR(twist[0], -max_vel, FD_TOL);
    EXPECT_NEAR(twist.segment<2>(1).norm(), 0.0, FD_TOL);
    EXPECT_NEAR(twist.tail<3>().norm(), 0.0, FD_TOL);
  }
  EXPECT_GT(num_cruising, 0);
}

TEST_F(ConstantTCPSpeedParameterizationUnit, RotatingTableWorkingFrame)  // NOLINT
{
  // The arm holds still while a turntable carrying the working frame rotates. Relative to the table the TCP sweeps an
  // arc, and the parameterization interpolates the chords between consecutive waypoints.
  addTurntable(*env_);

  const tesseract::common::ManipulatorInfo manip(TURNTABLE_GROUP, "table", "tool0");
  auto jg = env_->getJointGroup(manip.manipulator);
  ASSERT_EQ(jg->numJoints(), 7);
  ASSERT_EQ(jointIndex(*jg, "table_joint"), 6);

  const Eigen::VectorXd q0 = irb2400Configuration(*jg);
  const double sweep = 1.0;
  const int num_segments = 10;
  CompositeInstruction program = createJointSweep(*jg, q0, "table_joint", 0.0, sweep, num_segments);
  program.setManipulatorInfo(manip);

  const double max_vel = 0.1;
  const double max_rot_vel = 1.0;
  const double max_acc = 0.5;
  const double max_rot_acc = 5.0;
  const double eq_radius = std::min(max_vel / max_rot_vel, max_acc / max_rot_acc);
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createProfile(max_vel, max_rot_vel, max_acc, max_rot_acc));

  ConstantTCPSpeedParameterization time_parameterization(name_);
  ASSERT_TRUE(time_parameterization.compute(program, *env_, profiles));
  ASSERT_TRUE(checkForVelocityAndAcceleration(program));

  // Relative to the table the TCP moves on a circle of radius r about the table axis, turning by delta per segment.
  // KDL::Path_Line takes the longer of the chord and eq_radius * delta as the segment length.
  const Eigen::Isometry3d tcp_in_table =
      relativeTCPPose(*jg, q0, manip.working_frame, manip.tcp_frame, Eigen::Isometry3d::Identity());
  const double radius = tcp_in_table.translation().head<2>().norm();
  const double delta = sweep / num_segments;
  const double chord = 2.0 * radius * std::sin(0.5 * delta);
  ASSERT_GT(chord, eq_radius * delta) << "the test expects a translation dominated path";
  const double s_total = num_segments * std::max(chord, eq_radius * delta);

  const double t_final = stateAt(program, program.size() - 1).getTime();
  EXPECT_NEAR(t_final, trapezoidDuration(s_total, max_vel, max_acc), TIME_TOL);

  std::size_t num_cruising = 0;
  for (std::size_t i = 0; i < program.size(); ++i)
  {
    const auto& swp = stateAt(program, i);
    if (!isCruising(swp.getTime(), t_final, max_vel, max_acc))
      continue;

    ++num_cruising;
    SCOPED_TRACE("waypoint " + std::to_string(i));
    const Eigen::Matrix<double, 6, 1> twist = finiteDifferenceTwist(
        *jg, swp.getPosition(), swp.getVelocity(), manip.working_frame, manip.tcp_frame, Eigen::Isometry3d::Identity());

    // The profile moves along a chord at the commanded speed, while the TCP covers the arc and turns by delta
    EXPECT_NEAR(twist.head<3>().norm(), max_vel * arcOverChord(delta), FD_TOL);
    EXPECT_NEAR(twist.tail<3>().norm(), max_vel * delta / chord, FD_TOL);
  }
  EXPECT_GT(num_cruising, 0);
}

TEST_F(ConstantTCPSpeedParameterizationUnit, TCPOffsetJacobianDerivative)  // NOLINT
{
  // At constant path speed joint_1 turns at a constant rate, so the TCP moves on a circle about the z axis of base_link
  // and J * q_ddot + J_dot * q_dot is its centripetal acceleration, with J and J_dot both taken at the TCP, not at the
  // flange
  tesseract::common::ManipulatorInfo manip = manip_;
  Eigen::Isometry3d tcp_offset = Eigen::Isometry3d::Identity();
  tcp_offset.translation() = Eigen::Vector3d(0.1, 0.05, 0.3);
  manip.tcp_offset = tcp_offset;

  auto jg = env_->getJointGroup(manip.manipulator);
  const Eigen::VectorXd q0 = irb2400Configuration(*jg);
  CompositeInstruction program = createJointSweep(*jg, q0, "joint_1", 0.0, 1.0, 10);
  program.setManipulatorInfo(manip);

  const double max_vel = 0.2;
  const double max_acc = 1.0;
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createProfile(max_vel, 1.0, max_acc, 5.0));

  ConstantTCPSpeedParameterization time_parameterization(name_);
  ASSERT_TRUE(time_parameterization.compute(program, *env_, profiles));
  ASSERT_TRUE(checkForVelocityAndAcceleration(program));

  const double t_final = stateAt(program, program.size() - 1).getTime();
  std::size_t num_cruising = 0;
  for (std::size_t i = 0; i < program.size(); ++i)
  {
    const auto& swp = stateAt(program, i);
    if (!isCruising(swp.getTime(), t_final, max_vel, max_acc))
      continue;

    ++num_cruising;
    SCOPED_TRACE("waypoint " + std::to_string(i));
    const Eigen::VectorXd& q = swp.getPosition();
    const Eigen::VectorXd& q_dot = swp.getVelocity();
    const Eigen::MatrixXd jac = jg->calcJacobian(q, manip.tcp_frame, tcp_offset.translation());
    const Eigen::MatrixXd jac_plus = jg->calcJacobian(q + FD_STEP * q_dot, manip.tcp_frame, tcp_offset.translation());
    const Eigen::MatrixXd jac_minus = jg->calcJacobian(q - FD_STEP * q_dot, manip.tcp_frame, tcp_offset.translation());
    const Eigen::VectorXd jac_dot_q_dot = (jac_plus - jac_minus) * q_dot / (2.0 * FD_STEP);

    const Eigen::VectorXd task_acc = jac * swp.getAcceleration() + jac_dot_q_dot;
    const Eigen::Vector3d tcp = relativeTCPPose(*jg, q, manip.working_frame, manip.tcp_frame, tcp_offset).translation();
    const double rate = q_dot[jointIndex(*jg, "joint_1")];
    Eigen::VectorXd centripetal_acc = Eigen::VectorXd::Zero(6);
    centripetal_acc.head<2>() = -rate * rate * tcp.head<2>();
    EXPECT_NEAR((task_acc - centripetal_acc).norm(), 0.0, FD_TOL);
  }
  EXPECT_GT(num_cruising, 0);
}

TEST_F(ConstantTCPSpeedParameterizationUnit, RelativeTCPKinematicsFixedWorkingFrame)  // NOLINT
{
  // Working frame at the scene graph root: the chain is the plain arm, followed by the TCP offset
  auto jg = env_->getJointGroup(manip_.manipulator);
  const Eigen::VectorXd q = irb2400Configuration(*jg);
  checkRelativeTCPKinematics(
      *env_, *jg, manip_.working_frame, manip_.tcp_frame, skewedTCPOffset(), q, allJointsVelocity(jg->numJoints()));
}

TEST_F(ConstantTCPSpeedParameterizationUnit, RelativeTCPKinematicsTurntable)  // NOLINT
{
  // The chain goes up from the table through the reversed revolute table joint, then down the arm. The table joint is
  // the first chain joint but the last group joint.
  addTurntable(*env_);
  auto jg = env_->getJointGroup(TURNTABLE_GROUP);
  Eigen::VectorXd q = irb2400Configuration(*jg);
  q[jointIndex(*jg, "table_joint")] = 0.7;
  checkRelativeTCPKinematics(*env_, *jg, "table", "tool0", skewedTCPOffset(), q, allJointsVelocity(jg->numJoints()));
}

TEST(RelativeTCPKinematics, ExternalPositioner)  // NOLINT
{
  // The chain goes up from the positioner tool through both reversed prismatic joints, then down the arm
  auto env = createPositionerEnvironment();
  auto jg = env->getJointGroup("full_manipulator");
  Eigen::VectorXd q = irb2400Configuration(*jg);
  q[jointIndex(*jg, "positioner_joint_1")] = 0.2;
  q[jointIndex(*jg, "positioner_joint_2")] = -0.3;
  checkRelativeTCPKinematics(
      *env, *jg, "positioner_tool0", "tool0", skewedTCPOffset(), q, allJointsVelocity(jg->numJoints()));
}

TEST(RelativeTCPKinematics, GroupJointOffChain)  // NOLINT
{
  // The working frame is on the arm, so the positioner joints of the group do not move the TCP relative to it
  auto env = createPositionerEnvironment();
  auto jg = env->getJointGroup("full_manipulator");
  const Eigen::VectorXd q = irb2400Configuration(*jg);
  checkRelativeTCPKinematics(*env, *jg, "base_link", "tool0", skewedTCPOffset(), q, allJointsVelocity(jg->numJoints()));

  RelativeTCPKinematics kin =
      RelativeTCPKinematics::build(*env, jg->getJointIds(), "base_link", "tool0", Eigen::Isometry3d::Identity());
  const Eigen::MatrixXd jac = kin.calcJacobian(q);
  EXPECT_TRUE(jac.col(jointIndex(*jg, "positioner_joint_1")).isZero());
  EXPECT_TRUE(jac.col(jointIndex(*jg, "positioner_joint_2")).isZero());
}

TEST(RelativeTCPKinematics, ParkedPositioner)  // NOLINT
{
  // Only the arm is in the group. The positioner joints on the chain hold their environment values, away from zero.
  auto env = createPositionerEnvironment();
  env->setState({ { tesseract::common::JointId("positioner_joint_1"), 0.3 },
                  { tesseract::common::JointId("positioner_joint_2"), -0.2 } });
  auto jg = env->getJointGroup("manipulator");
  ASSERT_EQ(jg->numJoints(), 6);
  const Eigen::VectorXd q = irb2400Configuration(*jg);
  checkRelativeTCPKinematics(
      *env, *jg, "positioner_tool0", "tool0", skewedTCPOffset(), q, allJointsVelocity(jg->numJoints()));
}

TEST(RelativeTCPKinematics, ParkedArm)  // NOLINT
{
  // Only the positioner is in the group. The arm joints run forward down the chain to the TCP and hold their
  // environment values, while the reversed positioner joints move.
  auto env = createPositionerEnvironment();
  const auto arm = env->getJointGroup("manipulator");
  env->setState(arm->getJointIds(), irb2400Configuration(*arm));
  auto jg = env->getJointGroup("positioner");
  ASSERT_EQ(jg->numJoints(), 2);
  Eigen::VectorXd q(2);
  q[jointIndex(*jg, "positioner_joint_1")] = 0.2;
  q[jointIndex(*jg, "positioner_joint_2")] = -0.3;
  checkRelativeTCPKinematics(*env,
                             *jg,
                             "positioner_tool0",
                             "tool0",
                             skewedTCPOffset(),
                             q,
                             allJointsVelocity(jg->numJoints()),
                             GroupJacobian::TCP_FRAME_STATIC);
}

TEST(ConstantTCPSpeedParameterizationWorkingFrame, ParkedPositioner)  // NOLINT
{
  // The arm moves while the positioner carrying the working frame is parked at its environment values
  auto env = createPositionerEnvironment();
  env->setState({ { tesseract::common::JointId("positioner_joint_1"), 0.3 },
                  { tesseract::common::JointId("positioner_joint_2"), -0.2 } });

  const std::string name{ "ConstantTCPSpeedParameterizationWorkingFrame" };
  const tesseract::common::ManipulatorInfo manip("manipulator", "positioner_tool0", "tool0");
  auto jg = env->getJointGroup(manip.manipulator);
  CompositeInstruction program = createJointSweep(*jg, irb2400Configuration(*jg), "joint_1", 0.0, 1.0, 10);
  program.setManipulatorInfo(manip);

  const double max_vel = 0.1;
  const double max_acc = 0.5;
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name, DEFAULT_PROFILE_KEY, createProfile(max_vel, 1.0, max_acc, 5.0));

  ConstantTCPSpeedParameterization time_parameterization(name);
  ASSERT_TRUE(time_parameterization.compute(program, *env, profiles));
  ASSERT_TRUE(checkForVelocityAndAcceleration(program));
  checkCruisingSpeed(program, *jg, manip, max_vel, max_acc);
}

TEST_F(ConstantTCPSpeedParameterizationUnit, ParkedTurntable)  // NOLINT
{
  // The working frame is on the turntable, which is not in the arm group and holds its environment value
  addTurntable(*env_);
  env_->setState({ { tesseract::common::JointId("table_joint"), 0.7 } });
  auto jg = env_->getJointGroup(manip_.manipulator);
  const Eigen::VectorXd q = irb2400Configuration(*jg);
  checkRelativeTCPKinematics(*env_, *jg, "table", "tool0", skewedTCPOffset(), q, allJointsVelocity(jg->numJoints()));

  tesseract::common::ManipulatorInfo manip = manip_;
  manip.working_frame = "table";
  CompositeInstruction program = createJointSweep(*jg, q, "joint_1", 0.0, 1.0, 10);
  program.setManipulatorInfo(manip);

  const double max_vel = 0.1;
  const double max_acc = 0.5;
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createProfile(max_vel, 1.0, max_acc, 5.0));

  ConstantTCPSpeedParameterization time_parameterization(name_);
  ASSERT_TRUE(time_parameterization.compute(program, *env_, profiles));
  ASSERT_TRUE(checkForVelocityAndAcceleration(program));
  checkCruisingSpeed(program, *jg, manip, max_vel, max_acc);
}

TEST_F(ConstantTCPSpeedParameterizationUnit, RelativeTCPKinematicsFloatingJoints)  // NOLINT
{
  // Floating joints at both ends of the chain, set to non-identity transforms in the environment state
  addFloatingFrames(*env_);
  auto jg = env_->getJointGroup(manip_.manipulator);
  const Eigen::VectorXd q = irb2400Configuration(*jg);
  checkRelativeTCPKinematics(
      *env_, *jg, "fixture", "tool_tip", skewedTCPOffset(), q, allJointsVelocity(jg->numJoints()));
}

/**
 * @brief Expect a mimic joint's state value to differ from the value its mimic relation gives at the leader value, so
 * that holding the joint and moving it with its leader put the TCP in different places
 */
void expectStateContradictsMimic(double state_value, const MimicLink& spec, double leader_value)
{
  // Far above JACOBIAN_TOL, so a pose or Jacobian computed with the mimic relation applied fails the comparisons [rad,
  // m]
  constexpr double MIN_CONTRADICTION = 0.01;
  EXPECT_GT(std::abs(state_value - ((spec.multiplier * leader_value) + spec.offset)), MIN_CONTRADICTION);
}

TEST_F(ConstantTCPSpeedParameterizationUnit, RelativeTCPKinematicsMimicJointsHeld)  // NOLINT
{
  // The finger tip follows joint_6, a joint of the group, through two mimic relations. Tesseract does not propagate
  // mimic relations, so the joint group holds both mimic joints at their state values and is the oracle: the pose,
  // Jacobian and J_dot * q_dot must match its forward kinematics, its Jacobian and central differences of both.
  addMimicFingers(*env_);
  auto arm = env_->getJointGroup(manip_.manipulator);
  const Eigen::VectorXd q = irb2400Configuration(*arm);
  const Eigen::VectorXd q_dot = allJointsVelocity(arm->numJoints());
  expectStateContradictsMimic(FINGER_STATE, FINGER, q[jointIndex(*arm, "joint_6")]);
  expectStateContradictsMimic(FINGER_TIP_STATE, FINGER_TIP, FINGER_STATE);
  {
    SCOPED_TRACE("base_link to finger_tip");
    checkRelativeTCPKinematics(*env_, *arm, "base_link", FINGER_TIP.link, skewedTCPOffset(), q, q_dot);
  }
  {
    // Reversed: the mimic joints run up the chain from the working frame
    SCOPED_TRACE("finger_tip to base_link");
    checkRelativeTCPKinematics(
        *env_, *arm, FINGER_TIP.link, "base_link", skewedTCPOffset(), q, q_dot, GroupJacobian::TCP_FRAME_STATIC);
  }
}

TEST_F(ConstantTCPSpeedParameterizationUnit, MimicJointsHeldOnChain)  // NOLINT
{
  // Sweep joint_6, which the finger tip mimic joints follow in the scene graph, and check the TCP speed against the
  // joint group, which holds the mimic joints at their state values
  addMimicFingers(*env_);
  auto jg = env_->getJointGroup(manip_.manipulator);

  tesseract::common::ManipulatorInfo manip = manip_;
  manip.tcp_frame = FINGER_TIP.link;
  CompositeInstruction program = createJointSweep(*jg, irb2400Configuration(*jg), "joint_6", -0.3, 0.9, 10);
  program.setManipulatorInfo(manip);

  // The held finger tip circles the joint_6 axis at about 0.09 m. The rotational limits put the equivalent radius
  // (max_vel / rot_vel = max_acc / rot_acc = 0.01 m) well inside that, so the translational limits bind.
  const double max_vel = 0.1;
  const double max_acc = 0.5;
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createProfile(max_vel, 10.0, max_acc, 50.0));

  ConstantTCPSpeedParameterization time_parameterization(name_);
  ASSERT_TRUE(time_parameterization.compute(program, *env_, profiles));
  ASSERT_TRUE(checkForVelocityAndAcceleration(program));
  checkCruisingSpeed(program, *jg, manip, max_vel, max_acc);
}

/** @brief Agreement of joint velocities and accelerations with the joint path [rad/s, m/s, rad/s^2, m/s^2] */
constexpr double JOINT_PATH_TOL = 1e-9;

/**
 * @brief On this cell joint_6 turns about the tool origin and the positioner translates the working frame.
 * The two joint rates therefore measure the angular and linear TCP speeds directly. Both motions follow the
 * same progress u from 0 to 1, so the four physical limits give two independent bounds on u_dot and u_ddot.
 */
void checkStraightTCPSweep(const tesseract::environment::Environment& env,
                           const ConstantTCPSpeedParameterizationCompositeProfile::Ptr& profile,
                           double travel,
                           double angle)
{
  SCOPED_TRACE(::testing::Message() << "travel " << travel << " m, angle " << angle << " rad, angular acceleration "
                                    << profile->max_rotational_acceleration << " rad/s^2");
  const tesseract::common::ManipulatorInfo manip("full_manipulator", "positioner_tool0", "tool0");
  const auto group = env.getJointGroup(manip.manipulator);
  const Eigen::Index slide = jointIndex(*group, "positioner_joint_2");
  const Eigen::Index wrist = jointIndex(*group, "joint_6");
  const Eigen::VectorXd start = irb2400Configuration(*group);
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  constexpr std::size_t SEGMENTS = 10;  // Include the midpoint, where a triangular profile reaches peak speed.
  for (std::size_t i = 0; i <= SEGMENTS; ++i)
  {
    const double u = static_cast<double>(i) / SEGMENTS;
    StateWaypoint waypoint{ group->getJointIds(), start };
    waypoint.getPosition()[slide] += travel * u;
    waypoint.getPosition()[wrist] += angle * u;
    program.push_back(MoveInstruction(waypoint, MoveInstructionType::FREESPACE));
  }

  ConstantTCPSpeedParameterization timer("StraightTCPSweep");
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(timer.getName(), DEFAULT_PROFILE_KEY, profile);
  ASSERT_TRUE(timer.compute(program, env, profiles));
  ASSERT_TRUE(checkForVelocityAndAcceleration(program));

  const double speed = profile->max_velocity_scaling_factor /
                       std::max(travel / profile->max_translational_velocity, angle / profile->max_rotational_velocity);
  const double acceleration =
      profile->max_acceleration_scaling_factor /
      std::max(travel / profile->max_translational_acceleration, angle / profile->max_rotational_acceleration);
  const double duration = trapezoidDuration(1.0, speed, acceleration);
  const double peak_speed = std::min(speed, std::sqrt(acceleration));
  EXPECT_NEAR(stateAt(program, SEGMENTS).getTime(), duration, TIME_TOL);
  EXPECT_NEAR(stateAt(program, SEGMENTS / 2).getTime(), 0.5 * duration, TIME_TOL);
  for (std::size_t i = 0; i <= SEGMENTS; ++i)
  {
    SCOPED_TRACE("waypoint " + std::to_string(i));
    const auto& state = stateAt(program, i);
    const double u = static_cast<double>(i) / SEGMENTS;
    const double rate = std::min(peak_speed, std::sqrt(2.0 * acceleration * std::min(u, 1.0 - u)));
    EXPECT_NEAR(state.getVelocity()[slide], travel * rate, JOINT_PATH_TOL);
    EXPECT_NEAR(state.getVelocity()[wrist], angle * rate, JOINT_PATH_TOL);
    EXPECT_LE(std::abs(state.getAcceleration()[slide]), travel * acceleration + JOINT_PATH_TOL);
    EXPECT_LE(std::abs(state.getAcceleration()[wrist]), angle * acceleration + JOINT_PATH_TOL);
  }
  EXPECT_NEAR(stateAt(program, 0).getAcceleration()[slide], travel * acceleration, JOINT_PATH_TOL);
  EXPECT_NEAR(stateAt(program, 0).getAcceleration()[wrist], angle * acceleration, JOINT_PATH_TOL);
}

TEST(ConstantTCPSpeedParameterizationLimits, PermutedSlideAndWrist)  // NOLINT
{
  const auto env = createPositionerEnvironment();
  const tesseract::common::ManipulatorInfo manip("full_manipulator", "positioner_tool0", "tool0");
  const auto group = env->getJointGroup(manip.manipulator);
  auto ids = group->getJointIds();
  // The slide occupies the column the group uses for the wrist. Its displacement is in metres.
  const Eigen::Index slide = jointIndex(*group, "joint_6");
  const Eigen::Index wrist = jointIndex(*group, "positioner_joint_2");
  std::swap(ids[static_cast<std::size_t>(slide)], ids[static_cast<std::size_t>(wrist)]);
  constexpr std::size_t SEGMENTS = 10;
  constexpr double TRAVEL_M = 0.1;
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  for (std::size_t i = 0; i <= SEGMENTS; ++i)
  {
    StateWaypoint waypoint{ ids, Eigen::VectorXd::Zero(group->numJoints()) };
    waypoint.getPosition()[slide] = TRAVEL_M * static_cast<double>(i) / SEGMENTS;
    program.push_back(MoveInstruction(waypoint, MoveInstructionType::FREESPACE));
  }

  ConstantTCPSpeedParameterization timer("PermutedSlideAndWrist");
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(timer.getName(), DEFAULT_PROFILE_KEY, createProfile(0.1, 1.0, 0.5, 5.0));
  ASSERT_TRUE(timer.compute(program, *env, profiles));
  ASSERT_TRUE(checkForVelocityAndAcceleration(program));
  EXPECT_NEAR(stateAt(program, SEGMENTS).getTime(), trapezoidDuration(TRAVEL_M, 0.1, 0.5), TIME_TOL);
  EXPECT_NEAR(stateAt(program, 0).getAcceleration()[slide], 0.5, JOINT_PATH_TOL);
  EXPECT_NEAR(stateAt(program, SEGMENTS / 2).getVelocity()[slide], 0.1, JOINT_PATH_TOL);
  for (std::size_t i = 0; i <= SEGMENTS; ++i)
  {
    const auto& state = stateAt(program, i);
    EXPECT_EQ(state.getJointIds(), ids);
    EXPECT_DOUBLE_EQ(state.getPosition()[slide], TRAVEL_M * static_cast<double>(i) / SEGMENTS);
    EXPECT_DOUBLE_EQ(state.getPosition()[wrist], 0.0);
    EXPECT_DOUBLE_EQ(state.getVelocity()[wrist], 0.0);
    EXPECT_DOUBLE_EQ(state.getAcceleration()[wrist], 0.0);
  }
}

TEST_F(ConstantTCPSpeedParameterizationUnit, InvalidWaypointLeavesProgramUntimed)  // NOLINT
{
  addTurntable(*env_);  // A real joint in the scene, outside the arm group.
  ConstantTCPSpeedParameterization timer(name_);
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createProfile(0.1, 1.0, 0.5, 5.0));
  auto check_rejected = [&](const char* description, const auto& change) {
    SCOPED_TRACE(description);
    CompositeInstruction program = createStraightTrajectory();
    program.setManipulatorInfo(manip_);
    for (std::size_t i = 0; i < program.size(); ++i)
    {
      auto& state = program.at(i).as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
      change(state, i + 1 == program.size());
    }

    EXPECT_FALSE(timer.compute(program, *env_, profiles));
    for (std::size_t i = 0; i < program.size(); ++i)
    {
      const auto& state = stateAt(program, i);
      EXPECT_EQ(state.getVelocity().size(), 0);
      EXPECT_EQ(state.getAcceleration().size(), 0);
      EXPECT_DOUBLE_EQ(state.getTime(), 0.0);
    }
  };
  check_rejected("duplicate", [](StateWaypointPoly& state, bool) { state.getJointIds()[0] = state.getJointIds()[1]; });
  check_rejected("wrong group", [](StateWaypointPoly& state, bool) {
    state.getJointIds().back() = tesseract::common::JointId("table_joint");
  });
  check_rejected("order changes", [](StateWaypointPoly& state, bool last) {
    if (last)
      std::swap(state.getJointIds()[0], state.getJointIds()[1]);
  });
  check_rejected("missing label", [](StateWaypointPoly& state, bool last) {
    if (last)
      state.getJointIds().pop_back();
  });
  check_rejected("missing position", [](StateWaypointPoly& state, bool last) {
    if (last)
      state.getPosition().conservativeResize(state.getPosition().size() - 1);
  });
  check_rejected("nonfinite position", [](StateWaypointPoly& state, bool last) {
    if (last)
      state.getPosition()[0] = std::numeric_limits<double>::quiet_NaN();
  });
}

TEST_F(ConstantTCPSpeedParameterizationUnit, NonfiniteJointOutsideTCPChain)  // NOLINT
{
  // FK of the arm ignores the table, but its position still enters the joint path derivatives.
  addTurntable(*env_);
  const tesseract::common::ManipulatorInfo manip(TURNTABLE_GROUP, "base_link", "tool0");
  const auto group = env_->getJointGroup(manip.manipulator);
  CompositeInstruction program = createJointSweep(*group, irb2400Configuration(*group), "joint_1", 0.0, 0.1, 2);
  program.setManipulatorInfo(manip);
  auto& last = program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
  last.getPosition()[jointIndex(*group, "table_joint")] = std::numeric_limits<double>::infinity();

  ConstantTCPSpeedParameterization timer(name_);
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createProfile(0.1, 1.0, 0.5, 5.0));
  EXPECT_FALSE(timer.compute(program, *env_, profiles));
  EXPECT_EQ(stateAt(program, 0).getVelocity().size(), 0);
  EXPECT_EQ(last.getAcceleration().size(), 0);
}

TEST(ConstantTCPSpeedParameterizationLimits, PureRotation)  // NOLINT
{
  const auto env = createPositionerEnvironment();
  for (double angular_acceleration : { 5.0, 10.0, 2.5 })
  {
    const auto profile = createProfile(0.1, 1.0, 0.5, angular_acceleration);
    checkStraightTCPSweep(*env, profile, 0.0, 1.0);   // Trapezoidal for each acceleration.
    checkStraightTCPSweep(*env, profile, 0.0, 0.04);  // Triangular for each acceleration.
  }
}

TEST(ConstantTCPSpeedParameterizationLimits, RepeatedWristWaypoints)  // NOLINT
{
  const auto env = createPositionerEnvironment();
  const tesseract::common::ManipulatorInfo manip("full_manipulator", "positioner_tool0", "tool0");
  const auto group = env->getJointGroup(manip.manipulator);
  const Eigen::Index wrist = jointIndex(*group, "joint_6");
  const Eigen::VectorXd start = irb2400Configuration(*group);
  ConstantTCPSpeedParameterization timer("RepeatedWristWaypoints");
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(timer.getName(), DEFAULT_PROFILE_KEY, createProfile(0.1, 1.0, 0.5, 5.0));

  struct RepeatCase
  {
    int segments;
    std::size_t waypoint;
  };
  constexpr std::array<RepeatCase, 3> cases{ { { 1, 0 }, { 2, 1 }, { 1, 1 } } };
  // Signed triangular and trapezoidal wrist profiles, with and without a repeated waypoint.
  for (const double travel : { 0.07, -0.07, 1.0, -1.0 })
  {
    const double duration = trapezoidDuration(std::abs(travel), 1.0, 5.0);
    const double wrist_acceleration = std::copysign(5.0, travel);
    for (const auto& [segments, repeated] : cases)
    {
      SCOPED_TRACE(::testing::Message() << "wrist travel " << travel << ", segments " << segments << ", repeat "
                                        << repeated);
      const auto sweep = createJointSweep(*group, start, "joint_6", 0.0, travel, segments);
      auto reference = sweep;
      reference.setManipulatorInfo(manip);
      ASSERT_TRUE(timer.compute(reference, *env, profiles));
      CompositeInstruction program;
      program.setManipulatorInfo(manip);
      for (std::size_t i = 0; i < sweep.size(); ++i)
      {
        program.push_back(sweep.at(i));
        if (i == repeated)
          program.push_back(sweep.at(i));
      }

      ASSERT_TRUE(timer.compute(program, *env, profiles));
      ASSERT_TRUE(checkForVelocityAndAcceleration(program));
      const auto& first = stateAt(program, 0);
      const auto& last = stateAt(program, program.size() - 1);
      EXPECT_DOUBLE_EQ(first.getTime(), 0.0);
      EXPECT_NEAR(last.getTime(), duration, TIME_TOL);
      EXPECT_EQ(last.getTime(), stateAt(reference, reference.size() - 1).getTime());
      EXPECT_DOUBLE_EQ(first.getVelocity().norm(), 0.0);
      EXPECT_DOUBLE_EQ(last.getVelocity().norm(), 0.0);
      EXPECT_NEAR(first.getAcceleration()[wrist], wrist_acceleration, JOINT_PATH_TOL);
      EXPECT_NEAR(last.getAcceleration()[wrist], -wrist_acceleration, JOINT_PATH_TOL);

      const auto& before = stateAt(program, repeated);
      const auto& after = stateAt(program, repeated + 1);
      EXPECT_EQ(before.getTime(), after.getTime());
      EXPECT_DOUBLE_EQ((before.getVelocity() - after.getVelocity()).norm(), 0.0);
      EXPECT_DOUBLE_EQ((before.getAcceleration() - after.getAcceleration()).norm(), 0.0);
      if (segments == 2)
      {
        EXPECT_NEAR(before.getTime(), 0.5 * duration, TIME_TOL);
        const double peak_velocity = std::copysign(std::min(1.0, std::sqrt(5.0 * std::abs(travel))), travel);
        EXPECT_NEAR(before.getVelocity()[wrist], peak_velocity, JOINT_PATH_TOL);
      }
    }
  }
}

TEST(ConstantTCPSpeedParameterizationLimits, RejectCollapsedPositiveSlide)  // NOLINT
{
  const auto env = createPositionerEnvironment();
  const tesseract::common::ManipulatorInfo manip("full_manipulator", "positioner_tool0", "tool0");
  const auto group = env->getJointGroup(manip.manipulator);
  // At this angular speed [rad/s], one radian takes long enough that a one-second slide
  // cannot advance the accumulated clock. Both joints stay inside their travel limits.
  constexpr double SLOW_WRIST_SPEED_RAD_S = std::numeric_limits<double>::epsilon() / 16;
  constexpr double SLIDE_SPEED_M_S = 0.1;
  constexpr double SLIDE_DURATION_S = 1.0;
  auto program = createJointSweep(*group, irb2400Configuration(*group), "joint_6", 0.0, 1.0, 1);
  program.setManipulatorInfo(manip);
  StateWaypoint tail{ group->getJointIds(), stateAt(program, 1).getPosition() };
  tail.getPosition()[jointIndex(*group, "positioner_joint_2")] = SLIDE_SPEED_M_S * SLIDE_DURATION_S;

  ConstantTCPSpeedParameterization timer("CollapsedPositiveSlide");
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(
      timer.getName(), DEFAULT_PROFILE_KEY, createProfile(SLIDE_SPEED_M_S, SLOW_WRIST_SPEED_RAD_S, 0.5, 5.0));
  auto dwell = program;
  dwell.push_back(program.back());
  ASSERT_TRUE(timer.compute(dwell, *env, profiles));
  EXPECT_GT(stateAt(dwell, 1).getTime(), 0.0);
  EXPECT_EQ(stateAt(dwell, 1).getTime(), stateAt(dwell, 2).getTime());

  program.push_back(MoveInstruction(tail, MoveInstructionType::FREESPACE));
  ASSERT_FALSE(timer.compute(program, *env, profiles));
  for (std::size_t i = 0; i < program.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(stateAt(program, i).getTime(), 0.0);
    EXPECT_EQ(stateAt(program, i).getVelocity().size(), 0);
    EXPECT_EQ(stateAt(program, i).getAcceleration().size(), 0);
  }
}

TEST(ConstantTCPSpeedParameterizationLimits, BoundedWristTurnPreservesTravel)  // NOLINT
{
  // The tool lies on joint_6's axis. Its angular travel equals the commanded wrist travel, even when
  // the two endpoint orientations are closer in the opposite direction. A midpoint cannot change it.
  const auto env = createPositionerEnvironment();
  const tesseract::common::ManipulatorInfo manip("full_manipulator", "positioner_tool0", "tool0");
  const auto group = env->getJointGroup(manip.manipulator);
  const Eigen::Index wrist = jointIndex(*group, "joint_6");
  const Eigen::VectorXd start = irb2400Configuration(*group);
  ConstantTCPSpeedParameterization timer("BoundedWristTurn");
  const auto nominal = createProfile(0.1, 1.0, 0.5, 5.0);
  const auto scaled = createProfile(0.1, 1.0, 0.5, 5.0);
  scaled->max_velocity_scaling_factor = 0.5;
  scaled->max_acceleration_scaling_factor = 0.4;

  for (const auto& profile : { nominal, scaled })
  {
    const double speed = profile->max_rotational_velocity * profile->max_velocity_scaling_factor;
    const double acceleration = profile->max_rotational_acceleration * profile->max_acceleration_scaling_factor;
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(timer.getName(), DEFAULT_PROFILE_KEY, profile);
    // Straddle the half-turn boundary and include the long sweep between -2.9 and +2.9 rad.
    for (double travel : { -5.8, -3.2, -M_PI, -3.0, 3.0, M_PI, 3.2, 5.8 })
    {
      const double duration = trapezoidDuration(std::abs(travel), speed, acceleration);
      for (int segments : { 1, 2, 10 })
      {
        SCOPED_TRACE(::testing::Message()
                     << "travel " << travel << " rad, speed " << speed << " rad/s, segments " << segments);
        auto program = createJointSweep(*group, start, "joint_6", -0.5 * travel, 0.5 * travel, segments);
        program.setManipulatorInfo(manip);
        ASSERT_TRUE(timer.compute(program, *env, profiles));
        ASSERT_TRUE(checkForVelocityAndAcceleration(program));
        const auto last = static_cast<std::size_t>(segments);
        ASSERT_EQ(program.size(), last + 1);
        EXPECT_NEAR(stateAt(program, last).getTime(), duration, TIME_TOL);
        EXPECT_NEAR(stateAt(program, 0).getAcceleration()[wrist], std::copysign(acceleration, travel), JOINT_PATH_TOL);
        if (segments > 1)
        {
          const auto& midpoint = stateAt(program, last / 2);
          EXPECT_NEAR(midpoint.getTime(), 0.5 * duration, TIME_TOL);
          EXPECT_NEAR(midpoint.getVelocity()[wrist], std::copysign(speed, travel), JOINT_PATH_TOL);
        }
        for (int i = 0; i <= segments; ++i)
        {
          const auto& state = stateAt(program, static_cast<std::size_t>(i));
          EXPECT_EQ(state.getJointIds(), group->getJointIds());
          EXPECT_DOUBLE_EQ(state.getPosition()[wrist], -0.5 * travel + travel * i / segments);
          EXPECT_LE(std::abs(state.getVelocity()[wrist]), speed + JOINT_PATH_TOL);
          EXPECT_LE(std::abs(state.getAcceleration()[wrist]), acceleration + JOINT_PATH_TOL);
        }
      }
    }
  }
}

TEST_F(ConstantTCPSpeedParameterizationUnit, WindingUsesOnlyRelativeChainAxes)  // NOLINT
{
  // Both the wrist and the turntable move. Only the wrist rotates tool0 relative to base_link.
  // Switching the working frame to the table couples two axes over more than half a turn.
  addTurntable(*env_);
  const auto group = env_->getJointGroup(TURNTABLE_GROUP);
  constexpr double WRIST_END = 2.9;  // rad, the two endpoints are inside the wrist limits and 5.8 rad apart.
  constexpr double TABLE_END = 0.1;  // rad, a small simultaneous rotation of the working frame.
  const auto profile = createProfile(0.1, 1.0, 0.5, 5.0);
  ConstantTCPSpeedParameterization timer(name_);
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
  auto program = createJointSweep(*group, irb2400Configuration(*group), "joint_6", -WRIST_END, WRIST_END, 1);
  auto& last = program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
  last.getPosition()[jointIndex(*group, "table_joint")] = TABLE_END;
  program.setManipulatorInfo(tesseract::common::ManipulatorInfo(TURNTABLE_GROUP, "table", "tool0"));
  EXPECT_FALSE(timer.compute(program, *env_, profiles));
  for (std::size_t i = 0; i < program.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(stateAt(program, i).getTime(), 0.0);
    EXPECT_EQ(stateAt(program, i).getVelocity().size(), 0);
    EXPECT_EQ(stateAt(program, i).getAcceleration().size(), 0);
  }

  program.setManipulatorInfo(tesseract::common::ManipulatorInfo(TURNTABLE_GROUP, "base_link", "tool0"));
  ASSERT_TRUE(timer.compute(program, *env_, profiles));
  EXPECT_NEAR(
      stateAt(program, 1).getTime(),
      trapezoidDuration(2.0 * WRIST_END, profile->max_rotational_velocity, profile->max_rotational_acceleration),
      TIME_TOL);
}

TEST_F(ConstantTCPSpeedParameterizationUnit, RejectOverflowInOffChainJointBeforeWriting)  // NOLINT
{
  // Exercise the arithmetic range independently of the physical joint limits. The table is outside
  // the measured chain, so neither the wrist rotation nor the finite FK poses expose its overflow.
  addTurntable(*env_);
  const auto group = env_->getJointGroup(TURNTABLE_GROUP);
  const Eigen::Index table = jointIndex(*group, "table_joint");
  ConstantTCPSpeedParameterization timer(name_);
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createProfile(0.1, 1.0, 0.5, 5.0));
  const double largest = std::numeric_limits<double>::max();
  // Overflow the joint subtraction first, then only its derivative for a 0.1 m equivalent path.
  for (const double travel : { largest, largest / 2.0 })
  {
    auto q = irb2400Configuration(*group);
    q[table] = -travel;
    auto program = createJointSweep(*group, q, "joint_6", 0.0, 1.0, 1);
    program.setManipulatorInfo(tesseract::common::ManipulatorInfo(TURNTABLE_GROUP, "base_link", "tool0"));
    program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().getPosition()[table] = travel;
    ASSERT_FALSE(timer.compute(program, *env_, profiles));
    for (std::size_t i = 0; i < program.size(); ++i)
    {
      EXPECT_DOUBLE_EQ(stateAt(program, i).getTime(), 0.0);
      EXPECT_EQ(stateAt(program, i).getVelocity().size(), 0);
      EXPECT_EQ(stateAt(program, i).getAcceleration().size(), 0);
    }
  }
}

TEST(ConstantTCPSpeedParameterizationLimits, ScaledTranslationAndRotation)  // NOLINT
{
  const auto env = createPositionerEnvironment();
  const auto profile = createProfile(0.1, 1.0, 0.5, 2.5);
  profile->max_velocity_scaling_factor = 0.5;
  profile->max_acceleration_scaling_factor = 0.4;
  checkStraightTCPSweep(*env, profile, 0.15, 0.0);
  checkStraightTCPSweep(*env, profile, 0.15, 1.0);  // Linear speed, angular acceleration.
  profile->max_rotational_acceleration = 10.0;
  checkStraightTCPSweep(*env, profile, 0.075, 1.0);  // Angular speed, linear acceleration.
}

TEST(ConstantTCPSpeedParameterizationLimits, SubmicrometreSlideLimitsMixedMotion)  // NOLINT
{
  // Each step translates 0.9 micrometres and turns 1 microradian. The slide sets the triangular ramp.
  constexpr double TRAVEL_M = 9e-6;
  constexpr double ANGLE_RAD = 10e-6;
  const auto env = createPositionerEnvironment();
  checkStraightTCPSweep(*env, createProfile(0.1, 1.0, 0.5, 2.5), TRAVEL_M, ANGLE_RAD);
}

TEST(ConstantTCPSpeedParameterizationLimits, SubmicroradianTurnLimitsMixedMotion)  // NOLINT
{
  // Each step translates 2 micrometres and turns 0.4 microradians. The wrist limits both ramp and cruise.
  constexpr double TRAVEL_M = 20e-6;
  constexpr double ANGLE_RAD = 4e-6;
  const auto env = createPositionerEnvironment();
  checkStraightTCPSweep(*env, createProfile(0.1, 0.0001, 0.5, 0.01), TRAVEL_M, ANGLE_RAD);
}

TEST(ConstantTCPSpeedParameterizationLimits, InteriorTurnLimitsTheWholeProfile)  // NOLINT
{
  const auto env = createPositionerEnvironment();
  const tesseract::common::ManipulatorInfo manip("full_manipulator", "positioner_tool0", "tool0");
  const auto group = env->getJointGroup(manip.manipulator);
  const Eigen::Index slide = jointIndex(*group, "positioner_joint_2");
  const Eigen::Index wrist = jointIndex(*group, "joint_6");
  const Eigen::VectorXd start = irb2400Configuration(*group);
  CompositeInstruction program;
  program.setManipulatorInfo(manip);
  auto append = [&](double distance, double angle) {
    StateWaypoint waypoint{ group->getJointIds(), start };
    waypoint.getPosition()[slide] += distance;
    waypoint.getPosition()[wrist] += angle;
    program.push_back(MoveInstruction(waypoint, MoveInstructionType::FREESPACE));
  };
  append(0.0, 0.0);
  append(0.005, 0.0);
  append(0.005, 0.1);  // Inside the acceleration phase of the turn.
  append(0.005, 0.4);
  append(0.010, 0.4);

  ConstantTCPSpeedParameterization timer("InteriorTurn");
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(timer.getName(), DEFAULT_PROFILE_KEY, createProfile(0.1, 1.0, 0.5, 2.5));
  ASSERT_TRUE(timer.compute(program, *env, profiles));
  // At cruise the slides take 0.1 s in total and the turn 0.4 s. The turn requires a 1/2.5 s ramp.
  EXPECT_NEAR(stateAt(program, 4).getTime(), 0.1 + 0.4 + 1.0 / 2.5, TIME_TOL);
  EXPECT_NEAR(stateAt(program, 2).getAcceleration()[wrist], 2.5, JOINT_PATH_TOL);
}

TEST_F(ConstantTCPSpeedParameterizationUnit, InvalidTCPLimits)  // NOLINT
{
  CompositeInstruction program = createStraightTrajectory();
  program.setManipulatorInfo(manip_);
  ConstantTCPSpeedParameterization timer(name_);
  for (const auto& profile : { createProfile(0.0, 1.0, 0.5, 5.0),
                               createProfile(0.1, std::numeric_limits<double>::quiet_NaN(), 0.5, 5.0),
                               createProfile(0.1, 1.0, std::numeric_limits<double>::infinity(), 5.0),
                               createProfile(0.1, 1.0, 0.5, 0.0) })
  {
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
    EXPECT_THROW(timer.compute(program, *env_, profiles), std::runtime_error);  // NOLINT
  }
}

/**
 * @brief Check that the joint velocities and accelerations are those of the piecewise linear joint path
 * @details At every interior waypoint both are multiples of the joint step of the segment ending there, so a joint that
 * does not move has zero velocity and acceleration. In the cruise phase the velocity is the joint step over the time
 * step, and the acceleration is zero.
 */
void checkJointPathDynamics(const CompositeInstruction& program, double max_vel, double max_acc)
{
  const double t_final = stateAt(program, program.size() - 1).getTime();
  std::size_t num_cruising = 0;
  for (std::size_t i = 1; i + 1 < program.size(); ++i)
  {
    SCOPED_TRACE("waypoint " + std::to_string(i));
    const auto& previous = stateAt(program, i - 1);
    const auto& swp = stateAt(program, i);
    const Eigen::VectorXd step = swp.getPosition() - previous.getPosition();
    const Eigen::VectorXd direction = step.normalized();
    const Eigen::VectorXd& vel = swp.getVelocity();
    const Eigen::VectorXd& acc = swp.getAcceleration();

    EXPECT_GT(vel.dot(direction), 0.0);
    EXPECT_NEAR((vel - vel.dot(direction) * direction).norm(), 0.0, JOINT_PATH_TOL);
    EXPECT_NEAR((acc - acc.dot(direction) * direction).norm(), 0.0, JOINT_PATH_TOL);

    if (!isCruising(previous.getTime(), t_final, max_vel, max_acc) ||
        !isCruising(swp.getTime(), t_final, max_vel, max_acc))
      continue;

    ++num_cruising;
    EXPECT_NEAR((vel - step / (swp.getTime() - previous.getTime())).norm(), 0.0, JOINT_PATH_TOL);
    EXPECT_NEAR(acc.norm(), 0.0, JOINT_PATH_TOL);
  }
  EXPECT_GT(num_cruising, 0);
}

/** @brief Time a program at max_vel and max_acc, and check its dynamics against the joint path */
void checkTimedJointPath(CompositeInstruction program,
                         const tesseract::environment::Environment& env,
                         const tesseract::common::ManipulatorInfo& manip)
{
  const std::string name{ "ConstantTCPSpeedParameterizationJointPath" };
  const double max_vel = 0.1;
  const double max_acc = 0.5;
  program.setManipulatorInfo(manip);
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name, DEFAULT_PROFILE_KEY, createProfile(max_vel, 1.0, max_acc, 5.0));

  ConstantTCPSpeedParameterization time_parameterization(name);
  ASSERT_TRUE(time_parameterization.compute(program, env, profiles));
  ASSERT_TRUE(checkForVelocityAndAcceleration(program));
  checkJointPathDynamics(program, max_vel, max_acc);
}

TEST(ConstantTCPSpeedParameterizationJointPath, ExternalPositioner)  // NOLINT
{
  // Two prismatic and six revolute joints: the minimum-norm solution of J * q_dot = x_dot moves all of them
  auto env = createPositionerEnvironment();
  const tesseract::common::ManipulatorInfo manip("full_manipulator", "positioner_tool0", "tool0");
  auto jg = env->getJointGroup(manip.manipulator);
  const Eigen::VectorXd q0 = irb2400Configuration(*jg);
  for (const std::string joint : { "positioner_joint_1", "positioner_joint_2" })
  {
    SCOPED_TRACE(joint);
    checkTimedJointPath(createJointSweep(*jg, q0, joint, -0.25, 0.25, 10), *env, manip);
  }
}

TEST(ConstantTCPSpeedParameterizationJointPath, SevenAxisArm)  // NOLINT
{
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  auto env = std::make_shared<tesseract::environment::Environment>();
  const std::filesystem::path urdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
  const std::filesystem::path srdf_path(
      locator->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
  ASSERT_TRUE(env->init(urdf_path, srdf_path, locator));

  const tesseract::common::ManipulatorInfo manip("manipulator", "base_link", "tool0");
  auto jg = env->getJointGroup(manip.manipulator);
  Eigen::VectorXd q0(7);
  q0 << 0.3, 0.5, 0.2, -1.2, 0.3, 0.8, 0.1;
  for (const std::string joint : { "joint_a1", "joint_a3", "joint_a5" })
  {
    SCOPED_TRACE(joint);
    const double center = q0[jointIndex(*jg, joint)];
    checkTimedJointPath(createJointSweep(*jg, q0, joint, center - 0.2, center + 0.2, 10), *env, manip);
  }
}

TEST_F(ConstantTCPSpeedParameterizationUnit, JointPathSixAxisArm)  // NOLINT
{
  auto jg = env_->getJointGroup(manip_.manipulator);
  const Eigen::VectorXd q0 = irb2400Configuration(*jg);
  checkTimedJointPath(createJointSweep(*jg, q0, "joint_1", -0.1, 0.3, 10), *env_, manip_);
}

TEST_F(ConstantTCPSpeedParameterizationUnit, JointPathRepeatedWaypoint)  // NOLINT
{
  // A repeated waypoint adds no path length, so it gets the time and the dynamics of the waypoint it repeats
  auto jg = env_->getJointGroup(manip_.manipulator);
  const CompositeInstruction sweep = createJointSweep(*jg, irb2400Configuration(*jg), "joint_1", -0.1, 0.3, 10);

  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createProfile(0.1, 1.0, 0.5, 5.0));
  ConstantTCPSpeedParameterization time_parameterization(name_);

  for (const std::size_t repeated : { std::size_t{ 0 }, std::size_t{ 5 }, std::size_t{ 10 } })
  {
    SCOPED_TRACE("repeated waypoint " + std::to_string(repeated));
    CompositeInstruction program;
    for (std::size_t i = 0; i < sweep.size(); ++i)
    {
      program.push_back(sweep.at(i));
      if (i == repeated)
        program.push_back(sweep.at(i));
    }
    program.setManipulatorInfo(manip_);
    ASSERT_TRUE(time_parameterization.compute(program, *env_, profiles));

    const auto& first = stateAt(program, repeated);
    const auto& second = stateAt(program, repeated + 1);
    EXPECT_NEAR(first.getTime(), second.getTime(), TIME_TOL);
    EXPECT_TRUE(first.getVelocity().allFinite());
    EXPECT_NEAR((first.getVelocity() - second.getVelocity()).norm(), 0.0, JOINT_PATH_TOL);
    EXPECT_TRUE(second.getAcceleration().allFinite());
  }
}

TEST_F(ConstantTCPSpeedParameterizationUnit, JointMotionWithoutTCPMotionFails)  // NOLINT
{
  // The table is not between the working frame and the TCP, so a table motion has no TCP path length to time it with
  addTurntable(*env_);
  const tesseract::common::ManipulatorInfo manip(TURNTABLE_GROUP, "base_link", "tool0");
  auto jg = env_->getJointGroup(manip.manipulator);
  const Eigen::VectorXd q0 = irb2400Configuration(*jg);

  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createProfile(0.1, 1.0, 0.5, 5.0));
  ConstantTCPSpeedParameterization time_parameterization(name_);

  // The whole path, and one segment after an arm motion
  CompositeInstruction table_only = createJointSweep(*jg, q0, "table_joint", 0.0, 1.0, 2);
  table_only.setManipulatorInfo(manip);
  EXPECT_FALSE(time_parameterization.compute(table_only, *env_, profiles));

  CompositeInstruction arm_then_table = createJointSweep(*jg, q0, "joint_1", -0.1, 0.1, 5);
  StateWaypoint table_moved{ jg->getJointIds(), stateAt(arm_then_table, 5).getPosition() };
  table_moved.getPosition()[jointIndex(*jg, "table_joint")] = 0.5;
  arm_then_table.push_back(MoveInstruction(table_moved, MoveInstructionType::FREESPACE));
  arm_then_table.setManipulatorInfo(manip);
  EXPECT_FALSE(time_parameterization.compute(arm_then_table, *env_, profiles));
}

TEST_F(ConstantTCPSpeedParameterizationUnit, RelativeTCPKinematicsErrors)  // NOLINT
{
  auto arm = env_->getJointGroup(manip_.manipulator);
  const std::vector<tesseract::common::JointId>& ids = arm->getJointIds();
  const Eigen::Isometry3d identity = Eigen::Isometry3d::Identity();

  EXPECT_THROW(RelativeTCPKinematics::build(*env_, { "not_a_joint" }, "base_link", "tool0", identity),  // NOLINT
               UnknownGroupJointError);
  EXPECT_THROW(RelativeTCPKinematics::build(  // NOLINT
                   *env_,
                   { "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "joint_2" },
                   "base_link",
                   "tool0",
                   identity),
               DuplicateGroupJointError);
  EXPECT_THROW(RelativeTCPKinematics::build(*env_, ids, "not_a_link", "tool0", identity),  // NOLINT
               TCPChainParseError);
  EXPECT_THROW(RelativeTCPKinematics::build(*env_, ids, "", "tool0", identity),  // NOLINT
               TCPChainParseError);

  RelativeTCPKinematics kin = RelativeTCPKinematics::build(*env_, ids, "base_link", "tool0", identity);
  const Eigen::VectorXd too_short = Eigen::VectorXd::Zero(arm->numJoints() - 1);
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(arm->numJoints());
  EXPECT_THROW(kin.calcPose(too_short), JointVectorSizeError);                // NOLINT
  EXPECT_THROW(kin.calcJacobian(too_short), JointVectorSizeError);            // NOLINT
  EXPECT_THROW(kin.calcJacobianDotQDot(q, too_short), JointVectorSizeError);  // NOLINT
  EXPECT_THROW(kin.calcJacobianDotQDot(too_short, q), JointVectorSizeError);  // NOLINT

  // The parameterization raises the error rather than measuring the speed in another frame
  CompositeInstruction program = createStraightTrajectory();
  tesseract::common::ManipulatorInfo manip = manip_;
  manip.working_frame = "not_a_link";
  program.setManipulatorInfo(manip);
  tesseract::common::ProfileDictionary profiles;
  profiles.addProfile(name_, DEFAULT_PROFILE_KEY, createProfile(0.5, 0.5, 0.5, 0.5));
  ConstantTCPSpeedParameterization time_parameterization(name_);
  EXPECT_THROW(time_parameterization.compute(program, *env_, profiles), TCPChainParseError);  // NOLINT
}

TEST(TimeAtDistance, Trapezoidal)  // NOLINT
{
  // Long enough to reach max velocity: t_acc = 0.5, s_acc = 0.25, s_flat = 1.5, t_tot = 2.5
  const double v = 1.0;
  const double a = 2.0;
  const double s_total = 2.0;

  EXPECT_NEAR(timeAtDistance(0.0, s_total, v, a), 0.0, 1e-12);
  EXPECT_NEAR(timeAtDistance(0.125, s_total, v, a), std::sqrt(0.125), 1e-12);    // accelerating
  EXPECT_NEAR(timeAtDistance(0.25, s_total, v, a), 0.5, 1e-12);                  // end of acceleration
  EXPECT_NEAR(timeAtDistance(1.0, s_total, v, a), 1.25, 1e-12);                  // cruising
  EXPECT_NEAR(timeAtDistance(1.75, s_total, v, a), 2.0, 1e-12);                  // start of deceleration
  EXPECT_NEAR(timeAtDistance(1.9, s_total, v, a), 2.5 - std::sqrt(0.1), 1e-12);  // decelerating
  EXPECT_NEAR(timeAtDistance(2.0, s_total, v, a), 2.5, 1e-12);
}

TEST(TimeAtDistance, Triangular)  // NOLINT
{
  // Too short to reach max velocity (s_total < v^2 / a): v_peak = sqrt(0.5), s_acc = 0.25, t_tot = 2 * sqrt(0.5)
  const double v = 1.0;
  const double a = 1.0;
  const double s_total = 0.5;

  EXPECT_NEAR(timeAtDistance(0.125, s_total, v, a), 0.5, 1e-12);                         // accelerating
  EXPECT_NEAR(timeAtDistance(0.25, s_total, v, a), std::sqrt(0.5), 1e-12);               // peak velocity
  EXPECT_NEAR(timeAtDistance(0.375, s_total, v, a), 2.0 * std::sqrt(0.5) - 0.5, 1e-12);  // decelerating
  EXPECT_NEAR(timeAtDistance(0.5, s_total, v, a), 2.0 * std::sqrt(0.5), 1e-12);

  // Must not be the duration of an unclamped trapezoid: s_total / v + v / a
  EXPECT_GT(std::abs(timeAtDistance(s_total, s_total, v, a) - 1.5), 1e-3);
}

TEST(TimeAtDistance, BoundaryNoFlat)  // NOLINT
{
  // Exactly long enough to reach max velocity (s_total == v^2 / a), so there is no cruise segment
  const double v = 1.0;
  const double a = 1.0;
  const double s_total = 1.0;

  EXPECT_NEAR(timeAtDistance(0.25, s_total, v, a), std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(timeAtDistance(0.5, s_total, v, a), 1.0, 1e-12);
  EXPECT_NEAR(timeAtDistance(0.75, s_total, v, a), 2.0 - std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(timeAtDistance(1.0, s_total, v, a), 2.0, 1e-12);
}

TEST(TimeAtDistance, Clamping)  // NOLINT
{
  // Trapezoidal (t_tot = 2.5) and triangular (t_tot = 2 * sqrt(0.5)) profiles
  EXPECT_NEAR(timeAtDistance(-1.0, 2.0, 1.0, 2.0), 0.0, 1e-12);
  EXPECT_NEAR(timeAtDistance(3.0, 2.0, 1.0, 2.0), 2.5, 1e-12);
  EXPECT_NEAR(timeAtDistance(-1.0, 0.5, 1.0, 1.0), 0.0, 1e-12);
  EXPECT_NEAR(timeAtDistance(1.5, 0.5, 1.0, 1.0), 2.0 * std::sqrt(0.5), 1e-12);
}

TEST(TimeAtDistance, MatchesKDLProfile)  // NOLINT
{
  struct Params
  {
    const char* name;
    double v;
    double a;
    double s_total;
  };

  const std::array<Params, 3> cases{ {
      { "trapezoidal", 1.0, 2.0, 2.0 },
      { "triangular", 1.0, 1.0, 0.5 },
      { "no_flat", 1.0, 1.0, 1.0 },
  } };

  for (const auto& c : cases)
  {
    SCOPED_TRACE(c.name);

    KDL::VelocityProfile_Trap profile(c.v, c.a);
    profile.SetProfile(0.0, c.s_total);

    EXPECT_NEAR(timeAtDistance(c.s_total, c.s_total, c.v, c.a), profile.Duration(), 1e-9);

    // timeAtDistance must invert the profile that compute() samples with traj.Vel(t) / traj.Acc(t)
    const int n = 201;
    double prev_t = -1.0;
    for (int i = 0; i < n; ++i)
    {
      const double s = c.s_total * i / (n - 1);
      const double t = timeAtDistance(s, c.s_total, c.v, c.a);
      EXPECT_NEAR(profile.Pos(t), s, 1e-9) << "s = " << s;
      EXPECT_GE(t, prev_t) << "s = " << s;
      prev_t = t;
    }

    // Continuous across the acceleration -> cruise -> deceleration boundaries
    const double v_peak = std::min(c.v, std::sqrt(c.a * c.s_total));
    const double s_acc = 0.5 * v_peak * v_peak / c.a;
    const double eps = 1e-9;
    for (const double s_b : { s_acc, c.s_total - s_acc })
    {
      const double t_lo = timeAtDistance(s_b - eps, c.s_total, c.v, c.a);
      const double t_hi = timeAtDistance(s_b + eps, c.s_total, c.v, c.a);
      EXPECT_NEAR(t_lo, t_hi, 1e-6) << "boundary s = " << s_b;
    }
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  tesseract::common::getLogger()->set_level(spdlog::level::debug);
  return RUN_ALL_TESTS();
}
