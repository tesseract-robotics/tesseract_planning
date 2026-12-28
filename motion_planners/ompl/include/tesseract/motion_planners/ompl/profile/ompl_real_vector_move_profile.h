/**
 * @file ompl_real_vector_move_profile.h
 * @brief Tesseract OMPL real vector state space plan profile
 *
 * @author Levi Armstrong
 * @date June 18, 2020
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
#ifndef TESSERACT_MOTION_PLANNERS_OMPL_OMPL_REAL_VECTOR_MOVE_PROFILE_H
#define TESSERACT_MOTION_PLANNERS_OMPL_OMPL_REAL_VECTOR_MOVE_PROFILE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <vector>
#include <memory>
#include <functional>
#include <Eigen/Geometry>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/ompl/profile/ompl_profile.h>
#include <tesseract/motion_planners/ompl/ompl_solver_config.h>

#include <tesseract/collision/fwd.h>
#include <tesseract/collision/types.h>

#include <tesseract/command_language/fwd.h>
#include <tesseract/kinematics/fwd.h>
#include <tesseract/common/fwd.h>

namespace YAML
{
class Node;
}

namespace ompl::base
{
class StateSampler;
class StateSpace;
class StateValidityChecker;
class MotionValidator;
class OptimizationObjective;
}  // namespace ompl::base

namespace tesseract::motion_planners
{
/**
 * @brief OMPL does not support the concept of multi waypoint planning like descartes and trajopt. Because of this
 * every plan instruction will be its a seperate ompl motion plan and therefore planning information is relevent
 * for this motion planner in the profile.
 */
class OMPLRealVectorMoveProfile : public OMPLMoveProfile
{
public:
  using Ptr = std::shared_ptr<OMPLRealVectorMoveProfile>;
  using ConstPtr = std::shared_ptr<const OMPLRealVectorMoveProfile>;

  OMPLRealVectorMoveProfile();
  OMPLRealVectorMoveProfile(const YAML::Node& config, const tesseract::common::ProfilePluginFactory& plugin_factory);

  /** @brief The OMPL parallel planner solver config */
  OMPLSolverConfig solver_config;

  /** @brief The contact manager configuration */
  tesseract::collision::ContactManagerConfig contact_manager_config;

  /** @brief The collision check configuration */
  tesseract::collision::CollisionCheckConfig collision_check_config;

  /**
   * @brief Reporting distance (m) of the state collision validator's clearance(); 0 (default) means not computed
   * @details Must be finite and >= 0 (checked at YAML load and in createCollisionStateValidator). A value > 0
   * requires collision_check_config.type DISCRETE or LVS_DISCRETE, the types for which this profile builds a
   * StateCollisionValidator; createCollisionStateValidator throws ClearanceCollisionTypeError otherwise.
   * See StateCollisionValidator for what clearance() reports and which checker OMPL asks for it.
   */
  double clearance_distance{ 0.0 };

  std::unique_ptr<OMPLSolverConfig> createSolverConfig() const override;

  OMPLStateExtractor createStateExtractor(const tesseract::kinematics::JointGroup& manip) const override;

  std::unique_ptr<ompl::geometric::SimpleSetup>
  createSimpleSetup(const tesseract::command_language::MoveInstructionPoly& start_instruction,
                    const tesseract::command_language::MoveInstructionPoly& end_instruction,
                    const tesseract::common::ManipulatorInfo& composite_mi,
                    const std::shared_ptr<const tesseract::environment::Environment>& env) const override;

  bool operator==(const OMPLRealVectorMoveProfile& rhs) const;
  bool operator!=(const OMPLRealVectorMoveProfile& rhs) const;

protected:
  static void applyGoalStates(ompl::geometric::SimpleSetup& simple_setup,
                              const tesseract::kinematics::KinGroupIKInput& ik_input,
                              const tesseract::kinematics::KinematicGroup& manip,
                              tesseract::collision::DiscreteContactManager& contact_checker,
                              const Eigen::VectorXd& seed = Eigen::VectorXd());

  static void applyStartStates(ompl::geometric::SimpleSetup& simple_setup,
                               const tesseract::kinematics::KinGroupIKInput& ik_input,
                               const tesseract::kinematics::KinematicGroup& manip,
                               tesseract::collision::DiscreteContactManager& contact_checker,
                               const Eigen::VectorXd& seed = Eigen::VectorXd());

  static void applyGoalStates(ompl::geometric::SimpleSetup& simple_setup,
                              const Eigen::VectorXd& joint_waypoint,
                              const tesseract::kinematics::JointGroup& manip,
                              tesseract::collision::DiscreteContactManager& contact_checker);

  static void applyStartStates(ompl::geometric::SimpleSetup& simple_setup,
                               const Eigen::VectorXd& joint_waypoint,
                               const tesseract::kinematics::JointGroup& manip,
                               tesseract::collision::DiscreteContactManager& contact_checker);

  /**
   * @brief Create state sampler allocator
   * @param env The environment
   * @param prob The OMPL problem
   * @return OMPL state sampler allocator
   */
  virtual std::function<std::shared_ptr<ompl::base::StateSampler>(const ompl::base::StateSpace*)>
  createStateSamplerAllocator(const std::shared_ptr<const tesseract::environment::Environment>& /*env*/,
                              const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip) const;

  /**
   * @brief Create state validator which should not be the collision state validator
   * @param simple_setup The OMPL Simple Setup
   * @param env The environment
   * @param manip The manipulator
   * @param state_extractor The state extractor
   * @return OMPL state validator
   */
  virtual std::unique_ptr<ompl::base::StateValidityChecker>
  createStateValidator(const ompl::geometric::SimpleSetup& simple_setup,
                       const std::shared_ptr<const tesseract::environment::Environment>& env,
                       const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                       const OMPLStateExtractor& state_extractor) const;

  /**
   * @brief Create collision state validator
   * @param simple_setup The OMPL Simple Setup
   * @param env The environment
   * @param manip The manipulator
   * @param state_extractor The state extractor
   * @return A StateCollisionValidator with clearance_distance for DISCRETE and LVS_DISCRETE, otherwise nullptr
   * @throws ClearanceDistanceOutOfRangeError if clearance_distance is negative or not finite (for every type)
   * @throws ClearanceCollisionTypeError if clearance_distance is non-zero and the collision check type is not DISCRETE
   * or LVS_DISCRETE, since then no validator would compute clearance
   */
  virtual std::unique_ptr<ompl::base::StateValidityChecker>
  createCollisionStateValidator(const ompl::geometric::SimpleSetup& simple_setup,
                                const std::shared_ptr<const tesseract::environment::Environment>& env,
                                const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                const OMPLStateExtractor& state_extractor) const;

  /**
   * @brief Create motion validator
   * @param simple_setup The OMPL Simple Setup
   * @param env The environment
   * @param manip The manipulator
   * @param state_extractor The state extractor
   * @return OMPL motion validator
   */
  virtual std::unique_ptr<ompl::base::MotionValidator>
  createMotionValidator(const ompl::geometric::SimpleSetup& simple_setup,
                        const std::shared_ptr<const tesseract::environment::Environment>& env,
                        const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                        const OMPLStateExtractor& state_extractor,
                        const std::shared_ptr<ompl::base::StateValidityChecker>& svc_without_collision) const;

  /**
   * @brief Create OMPL optimization object
   * @param simple_setup The OMPL Simple Setup
   * @param env The environment
   * @param manip The manipulator
   * @param state_extractor The state extractor
   * @return OMPL optimization objective
   */
  virtual std::unique_ptr<ompl::base::OptimizationObjective>
  createOptimizationObjective(const ompl::geometric::SimpleSetup& simple_setup,
                              const std::shared_ptr<const tesseract::environment::Environment>& env,
                              const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                              const OMPLStateExtractor& state_extractor) const;
};
}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_OMPL_OMPL_REAL_VECTOR_MOVE_PROFILE_H
