/**
 * @file descartes_robot_sampler.h
 * @brief Tesseract Descartes Kinematics Sampler
 *
 * @author Levi Armstrong
 * @date June 25, 2020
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
#ifndef TESSERACT_MOTION_PLANNERS_DESCARTES_ROBOT_SAMPLER_H
#define TESSERACT_MOTION_PLANNERS_DESCARTES_ROBOT_SAMPLER_H
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <descartes_light/core/waypoint_sampler.h>
#include <Eigen/Geometry>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/types.h>
#include <tesseract/kinematics/fwd.h>
#include <tesseract/motion_planners/descartes/descartes_utils.h>

namespace tesseract::motion_planners
{
class DescartesCollision;

template <typename FloatType>
class DescartesRobotSampler : public descartes_light::WaypointSampler<FloatType>
{
public:
  /**
   * @brief This is a descartes sampler for a robot.
   * @param target_pose The target pose in robot base link coordinates
   * @param target_pose_sampler The target pose sampler function to be used
   * @param manip The manipulator kinematic group object
   * @param collision The collision interface
   * @param robot_tcp The robot tcp to be used.
   * @param allow_collision If true and no valid solution was found it will return the best of the worst
   * @param use_redundant_joint_solutions If true, add the redundant solutions of each valid IK solution
   * @details The sampler keeps every IK solution the kinematic group returns that passes the collision check. Filter
   * the samples further with a descartes_light::StateEvaluator, which the solver applies before it builds edges.
   */
  DescartesRobotSampler(tesseract::common::LinkId target_working_frame,
                        const Eigen::Isometry3d& target_pose,  // NOLINT(modernize-pass-by-value)
                        PoseSamplerFn target_pose_sampler,
                        std::shared_ptr<const tesseract::kinematics::KinematicGroup> manip,
                        std::shared_ptr<DescartesCollision> collision,
                        tesseract::common::LinkId tcp_frame,
                        const Eigen::Isometry3d& tcp_offset,  // NOLINT(modernize-pass-by-value)
                        bool allow_collision,
                        bool use_redundant_joint_solutions);

  std::vector<descartes_light::StateSample<FloatType>> sample() const override;

  void print(std::ostream& os) const override;

  /** @brief Why the last sample() call found no valid state, or a success note; empty before sampling */
  const std::string& getErrorString() const;

private:
  /** @brief The target pose working frame */
  tesseract::common::LinkId target_working_frame_;

  /** @brief The target pose to sample */
  Eigen::Isometry3d target_pose_;

  /** @brief The target pose to sample */
  PoseSamplerFn target_pose_sampler_;

  /** @brief The manipulator kinematic group */
  std::shared_ptr<const tesseract::kinematics::KinematicGroup> manip_;

  /** @brief The collision interface */
  std::shared_ptr<DescartesCollision> collision_;

  /** @brief The robot tool center point frame */
  tesseract::common::LinkId tcp_frame_;

  /** @brief The robot tool center point */
  Eigen::Isometry3d tcp_offset_;

  /** @brief Flag indicating whether states found to be in collision should be returned */
  bool allow_collision_;

  /** @brief The number of joints in the robot */
  int dof_;

  /** @brief The seed for inverse kinematics which is zeros */
  Eigen::VectorXd ik_seed_;

  /** @brief Should redundant solutions be used */
  bool use_redundant_joint_solutions_{ false };

  /** @brief String message to print out with details about planning failure */
  mutable std::string error_string_;
};

using DescartesRobotSamplerF = DescartesRobotSampler<float>;
using DescartesRobotSamplerD = DescartesRobotSampler<double>;

}  // namespace tesseract::motion_planners
#endif  // TESSERACT_MOTION_PLANNERS_DESCARTES_ROBOT_SAMPLER_H
