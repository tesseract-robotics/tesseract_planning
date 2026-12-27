/**
 * @file simple_planner_test_utils.cpp
 * @brief
 *
 * @author Matthew Powelson
 * @date July 23, 2020
 *
 * @copyright Copyright (c) 2020, Southwest Research Institute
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
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/kinematics/joint_group.h>
#include <tesseract/environment/environment.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/joint_state.h>
#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/utils.h>

using namespace tesseract::environment;

class TesseractPlanningSimplePlannerUnit : public ::testing::Test
{
protected:
  Environment::Ptr env_;
  tesseract::common::ManipulatorInfo manip_info_;
  std::vector<tesseract::common::JointId> joint_ids_;

  /** @brief A reachable joint position far from the current state (zeros), so IK seeded there lands elsewhere */
  const Eigen::VectorXd far_position_ = (Eigen::VectorXd(7) << 0.5, 0.8, -0.6, -1.2, 0.4, 0.9, -0.3).finished();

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

    manip_info_.manipulator = "manipulator";
    manip_info_.tcp_frame = "tool0";
    manip_info_.working_frame = "base_link";
    joint_ids_ = env_->getJointGroup("manipulator")->getJointIds();
  }

  /** @brief A seedless freespace move to a Cartesian position out of the robot's reach, so IK has no solution */
  tesseract::command_language::MoveInstruction unreachableMove(const Eigen::Vector3d& position = { 5, 0, 1 }) const
  {
    tesseract::command_language::CartesianWaypoint wp{ Eigen::Isometry3d::Identity() };
    wp.getTransform().translation() = position;
    return tesseract::command_language::MoveInstruction(
        wp, tesseract::command_language::MoveInstructionType::FREESPACE, "TEST_PROFILE", manip_info_);
  }

  /**
   * @brief A seedless Cartesian instruction at the tool pose of a joint position, and its generated form, which
   * carries that position as its seed, as the planner passes them to the next segment
   */
  std::pair<tesseract::command_language::MoveInstruction, tesseract::command_language::MoveInstruction>
  seededCartesianStart(const Eigen::VectorXd& position, tesseract::command_language::MoveInstructionType type) const
  {
    const auto joint_group = env_->getJointGroup(manip_info_.manipulator);
    const tesseract::command_language::CartesianWaypoint wp{ joint_group->calcFwdKin(position).at(
        manip_info_.tcp_frame) };
    const tesseract::command_language::MoveInstruction instr(wp, type, "TEST_PROFILE", manip_info_);
    tesseract::command_language::MoveInstruction seed{ instr };
    seed.getWaypoint().as<tesseract::command_language::CartesianWaypointPoly>().setSeed(
        tesseract::common::JointState(joint_ids_, position));
    return { instr, seed };
  }

  /** @brief Expect every generated state, a joint position or a Cartesian seed, to be at a joint position */
  static void expectAllStatesAt(const std::vector<tesseract::command_language::MoveInstructionPoly>& instructions,
                                const Eigen::VectorXd& position)
  {
    for (const auto& mi : instructions)
      EXPECT_TRUE(position.isApprox(tesseract::command_language::getJointPosition(mi.getWaypoint()), 1e-5));
  }
};
