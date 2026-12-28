/**
 * @file ompl_real_vector_move_profile.cpp
 * @brief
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/tools/multiplan/ParallelPlan.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/goals/GoalStates.h>
#include <boost/algorithm/string.hpp>
#include <tesseract/common/logging.h>
#include <yaml-cpp/yaml.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/waypoint_poly.h>
#include <tesseract/command_language/poly/cartesian_waypoint_poly.h>
#include <tesseract/command_language/poly/joint_waypoint_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/command_language/utils.h>

#include <tesseract/motion_planners/types.h>
#include <tesseract/motion_planners/ompl/profile/ompl_real_vector_move_profile.h>
#include <tesseract/motion_planners/ompl/utils.h>

#include <tesseract/motion_planners/ompl/ompl_planner_configurator.h>
#include <tesseract/motion_planners/ompl/continuous_motion_validator.h>
#include <tesseract/motion_planners/ompl/discrete_motion_validator.h>
#include <tesseract/motion_planners/ompl/state_collision_validator.h>
#include <tesseract/motion_planners/ompl/compound_state_validator.h>

#include <tesseract/motion_planners/ompl/yaml_extensions.h>
#include <tesseract/collision/yaml_extensions.h>

#include <tesseract/kinematics/utils.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/kinematic_group.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/environment/environment.h>
#include <tesseract/state_solver/state_solver.h>

#include <tesseract/common/profile_plugin_factory.h>
#include <tesseract/common/joint_state.h>

#include <sstream>

namespace tesseract::motion_planners
{
namespace
{
/**
 * @brief Reject a joint start/goal state that OMPL can never use, clamping it into the limits otherwise.
 * @details OMPL's planners silently drop start/goal states that violate the state space bounds (the joint limits) or
 * fail validity, then keep retrying until planning_time is exhausted and report a timeout. With continuous collision
 * checking the state validator does not check collision at all, so a colliding state is only caught by motions out of
 * it, which all fail. Either way the problem is infeasible, so it is rejected here with the cause. With collision
 * checking disabled OMPL never checks collision, so a colliding state is plannable and only the limits are checked.
 * @param state Joint state, clamped into the limits when within tolerance of them
 * @param check_collision Whether to reject a state in collision
 * @param state_name "Start" or "Goal", used in the error message
 * @throws std::runtime_error if the state is outside the joint limits, or in collision when check_collision is set
 */
void validateJointState(Eigen::VectorXd& state,
                        const tesseract::kinematics::JointGroup& manip,
                        tesseract::collision::DiscreteContactManager& contact_checker,
                        bool check_collision,
                        const std::string& state_name)
{
  const Eigen::MatrixX2d& joint_limits = manip.getLimits().joint_limits;
  if (!tesseract::common::satisfiesLimits<double>(state, joint_limits))
  {
    std::ostringstream msg;
    msg << "In OMPLRealVectorMoveProfile: " << state_name << " state is outside joint limits:";
    const std::vector<tesseract::common::JointId>& joint_ids = manip.getJointIds();
    for (Eigen::Index i = 0; i < state.size(); ++i)
    {
      if (state(i) < joint_limits(i, 0) || state(i) > joint_limits(i, 1))
        msg << " " << joint_ids[static_cast<std::size_t>(i)].name() << " = " << state(i) << " not in ["
            << joint_limits(i, 0) << ", " << joint_limits(i, 1) << "]";
    }
    throw std::runtime_error(msg.str());
  }
  tesseract::common::enforceLimits<double>(state, joint_limits);

  if (!check_collision)
    return;

  // Collision checking happens in the motion validators instead of the isValid function to avoid unnecessary
  // collision checks, so the provided start and end positions are checked here with a discrete contact manager.
  tesseract::collision::ContactResultMap contact_map;
  if (checkStateInCollision(contact_map, contact_checker, manip, state))
  {
    std::ostringstream msg;
    msg << "In OMPLRealVectorMoveProfile: " << state_name << " state is in collision:";
    for (const auto& contact_vec : contact_map)
    {
      const auto [link1, link2] = contact_vec.first.orderedNameView();
      for (const auto& contact : contact_vec.second)
        msg << " (" << link1 << ", " << link2 << ", distance " << contact.distance << ")";
    }
    throw std::runtime_error(msg.str());
  }
}
}  // namespace

OMPLRealVectorMoveProfile::OMPLRealVectorMoveProfile()
{
  solver_config.planners = { std::make_shared<const RRTConnectConfigurator>(),
                             std::make_shared<const RRTConnectConfigurator>() };
}
OMPLRealVectorMoveProfile::OMPLRealVectorMoveProfile(const YAML::Node& config,
                                                     const tesseract::common::ProfilePluginFactory& /*plugin_factory*/)
  : OMPLRealVectorMoveProfile()
{
  try
  {
    if (YAML::Node n = config["solver_config"])
      solver_config = n.as<OMPLSolverConfig>();

    if (YAML::Node n = config["contact_manager_config"])
      contact_manager_config = n.as<tesseract::collision::ContactManagerConfig>();

    if (YAML::Node n = config["collision_check_config"])
      collision_check_config = n.as<tesseract::collision::CollisionCheckConfig>();
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("OMPLRealVectorMoveProfile: Failed to parse yaml config! Details: " +
                             std::string(e.what()));
  }
}

std::unique_ptr<OMPLSolverConfig> OMPLRealVectorMoveProfile::createSolverConfig() const
{
  return std::make_unique<OMPLSolverConfig>(solver_config);
}

OMPLStateExtractor OMPLRealVectorMoveProfile::createStateExtractor(const tesseract::kinematics::JointGroup& manip) const
{
  const auto dof = static_cast<unsigned>(manip.numJoints());
  return [dof](const ompl::base::State* state) -> Eigen::Map<Eigen::VectorXd> {
    return RealVectorStateSpaceExtractor(state, dof);
  };
}

std::unique_ptr<ompl::geometric::SimpleSetup> OMPLRealVectorMoveProfile::createSimpleSetup(
    const tesseract::command_language::MoveInstructionPoly& start_instruction,
    const tesseract::command_language::MoveInstructionPoly& end_instruction,
    const tesseract::common::ManipulatorInfo& composite_mi,
    const std::shared_ptr<const tesseract::environment::Environment>& env) const
{
  // Start and End Manipulator Information
  // These should have the same manipulator name but could have different ik sovler name
  tesseract::common::ManipulatorInfo start_mi = composite_mi.getCombined(start_instruction.getManipulatorInfo());
  tesseract::common::ManipulatorInfo end_mi = composite_mi.getCombined(end_instruction.getManipulatorInfo());

  // Get kinematics
  tesseract::kinematics::JointGroup::ConstPtr manip = env->getJointGroup(end_mi.manipulator);
  const auto dof = static_cast<unsigned>(manip->numJoints());
  const std::vector<tesseract::common::JointId>& joint_ids = manip->getJointIds();
  const Eigen::MatrixX2d limits = manip->getLimits().joint_limits;

  // Construct the OMPL state space for this manipulator
  ompl::base::StateSpacePtr state_space_ptr;

  auto rss = std::make_shared<ompl::base::RealVectorStateSpace>();
  for (unsigned i = 0; i < dof; ++i)
    rss->addDimension(joint_ids[i].name(), limits(i, 0), limits(i, 1));

  rss->setStateSamplerAllocator(createStateSamplerAllocator(env, manip));

  state_space_ptr = rss;

  // Setup Longest Valid Segment
  processLongestValidSegment(state_space_ptr, collision_check_config);

  // Create Simple Setup from state space
  auto simple_setup = std::make_unique<ompl::geometric::SimpleSetup>(state_space_ptr);

  // Create state extractor
  OMPLStateExtractor state_extractor = createStateExtractor(*manip);

  // Setup state validators
  auto csvc = std::make_shared<CompoundStateValidator>();
  ompl::base::StateValidityCheckerPtr svc_without_collision =
      createStateValidator(*simple_setup, env, manip, state_extractor);
  if (svc_without_collision != nullptr)
    csvc->addStateValidator(svc_without_collision);

  auto svc_collision = createCollisionStateValidator(*simple_setup, env, manip, state_extractor);
  if (svc_collision != nullptr)
    csvc->addStateValidator(std::move(svc_collision));

  simple_setup->setStateValidityChecker(csvc);

  // Setup motion validation (i.e. collision checking)
  auto mv = createMotionValidator(*simple_setup, env, manip, state_extractor, svc_without_collision);
  if (mv != nullptr)
    simple_setup->getSpaceInformation()->setMotionValidator(std::move(mv));

  // make sure the planners run until the time limit, and get the best possible solution
  if (solver_config.optimize)
  {
    auto obj = createOptimizationObjective(*simple_setup, env, manip, state_extractor);
    if (obj != nullptr)
      simple_setup->getProblemDefinition()->setOptimizationObjective(std::move(obj));
  }

  // Collision checker for validating start and goal states
  tesseract::collision::DiscreteContactManager::UPtr contact_checker = env->getDiscreteContactManager();
  contact_checker->applyContactManagerConfig(contact_manager_config);
  contact_checker->setCollisionObjectsTransform(env->getState().link_transforms);
  const bool check_collision = (collision_check_config.type != tesseract::collision::CollisionEvaluatorType::NONE);

  // Add start states
  if (start_instruction.getWaypoint().isJointWaypoint() || start_instruction.getWaypoint().isStateWaypoint())
  {
    tesseract::kinematics::JointGroup::ConstPtr joint_group = env->getJointGroup(start_mi.manipulator);
    assert(checkJointPositionFormat(joint_group->getJointIds(), start_instruction.getWaypoint()));
    contact_checker->setActiveCollisionObjects(joint_group->getActiveLinkIds());
    const Eigen::VectorXd& cur_position = getJointPosition(start_instruction.getWaypoint());
    applyStartStates(*simple_setup, cur_position, *joint_group, *contact_checker, check_collision);
  }
  else if (start_instruction.getWaypoint().isCartesianWaypoint())
  {
    const auto& cur_wp = start_instruction.getWaypoint().as<tesseract::command_language::CartesianWaypointPoly>();
    Eigen::Isometry3d tcp_offset = env->findTCPOffset(start_mi);
    Eigen::Isometry3d tcp_frame_cwp = cur_wp.getTransform() * tcp_offset.inverse();
    tesseract::kinematics::KinematicGroup::ConstPtr kin_group;
    if (start_mi.manipulator_ik_solver.empty())
      kin_group = env->getKinematicGroup(start_mi.manipulator);
    else
      kin_group = env->getKinematicGroup(start_mi.manipulator, start_mi.manipulator_ik_solver);

    contact_checker->setActiveCollisionObjects(kin_group->getActiveLinkIds());
    tesseract::kinematics::KinGroupIKInput ik_input(tcp_frame_cwp, start_mi.working_frame, start_mi.tcp_frame);
    const Eigen::VectorXd seed = cur_wp.hasSeed() ? cur_wp.getSeed().position : Eigen::VectorXd();
    applyStartStates(*simple_setup, ik_input, *kin_group, *contact_checker, seed);
  }
  else
  {
    throw std::runtime_error("OMPL, unsupported waypoint type");
  }

  // Add Goal states
  if (end_instruction.getWaypoint().isJointWaypoint() || end_instruction.getWaypoint().isStateWaypoint())
  {
    tesseract::kinematics::JointGroup::ConstPtr joint_group = env->getJointGroup(end_mi.manipulator);
    assert(checkJointPositionFormat(joint_group->getJointIds(), end_instruction.getWaypoint()));
    contact_checker->setActiveCollisionObjects(joint_group->getActiveLinkIds());
    const Eigen::VectorXd& cur_position = getJointPosition(end_instruction.getWaypoint());
    applyGoalStates(*simple_setup, cur_position, *joint_group, *contact_checker, check_collision);
  }
  else if (end_instruction.getWaypoint().isCartesianWaypoint())
  {
    const auto& cur_wp = end_instruction.getWaypoint().as<tesseract::command_language::CartesianWaypointPoly>();
    Eigen::Isometry3d tcp_offset = env->findTCPOffset(end_mi);
    Eigen::Isometry3d tcp_frame_cwp = cur_wp.getTransform() * tcp_offset.inverse();
    tesseract::kinematics::KinematicGroup::ConstPtr kin_group;
    if (end_mi.manipulator_ik_solver.empty())
      kin_group = env->getKinematicGroup(end_mi.manipulator);
    else
      kin_group = env->getKinematicGroup(end_mi.manipulator, end_mi.manipulator_ik_solver);

    contact_checker->setActiveCollisionObjects(kin_group->getActiveLinkIds());
    tesseract::kinematics::KinGroupIKInput ik_input(tcp_frame_cwp, end_mi.working_frame, end_mi.tcp_frame);
    const Eigen::VectorXd seed = cur_wp.hasSeed() ? cur_wp.getSeed().position : Eigen::VectorXd();
    applyGoalStates(*simple_setup, ik_input, *kin_group, *contact_checker, seed);
  }
  else
  {
    throw std::runtime_error("OMPL, unsupported waypoint type");
  }

  return simple_setup;
}

void OMPLRealVectorMoveProfile::applyGoalStates(ompl::geometric::SimpleSetup& simple_setup,
                                                const tesseract::kinematics::KinGroupIKInput& ik_input,
                                                const tesseract::kinematics::KinematicGroup& manip,
                                                tesseract::collision::DiscreteContactManager& contact_checker,
                                                const Eigen::VectorXd& seed)
{
  /** @todo Need to add Descartes pose sample to ompl profile */
  const auto dof = manip.numJoints();
  tesseract::common::KinematicLimits limits = manip.getLimits();

  auto goal_states = std::make_shared<ompl::base::GoalStates>(simple_setup.getSpaceInformation());
  std::vector<tesseract::collision::ContactResultMap> contact_map_vec;

  // Use the seed attached to the Cartesian waypoint when one is provided, otherwise fall back to the
  // zero seed. For seed-dependent solvers that return a single solution (e.g. KDL-LMA), a hardcoded
  // zero seed can converge to an out-of-limits branch of the solution manifold; the limit filter then
  // discards it and an otherwise-reachable goal ends up with an empty solution set.
  //
  // The waypoint seed is used PREFERENTIALLY, not exclusively: a seed produced upstream without
  // collision awareness (e.g. the simple planner's interpolation states) can equally steer a
  // single-solution solver onto a branch that is in collision. If the seeded pass contributes no
  // valid goal state, a second pass with the legacy zero seed recovers the previous behavior so a
  // reachable goal is never lost to an unlucky seed.
  const bool has_wp_seed = (seed.size() == static_cast<Eigen::Index>(dof));

  auto addStatesForSeed = [&](const Eigen::VectorXd& ik_seed) {
    /** @brief Making this thread_local does not help because it is not called enough during planning */
    tesseract::kinematics::IKSolutions joint_solutions;
    manip.calcInvKin(joint_solutions, { ik_input }, ik_seed);
    contact_map_vec.reserve(contact_map_vec.size() + joint_solutions.size());

    for (Eigen::VectorXd& solution : joint_solutions)
    {
      contact_map_vec.emplace_back();

      // Check limits
      if (tesseract::common::satisfiesLimits<double>(solution, limits.joint_limits))
      {
        tesseract::common::enforceLimits<double>(solution, limits.joint_limits);
      }
      else
      {
        TESSERACT_LOG_DEBUG("In OMPLRealVectorMoveProfile: Goal state has invalid bounds");
      }

      // Get discrete contact manager for testing provided start and end position
      // This is required because collision checking happens in motion validators now
      // instead of the isValid function to avoid unnecessary collision checks.
      if (!checkStateInCollision(contact_map_vec.back(), contact_checker, manip, solution))
      {
        {
          ompl::base::ScopedState<> goal_state(simple_setup.getStateSpace());
          for (unsigned j = 0; j < dof; ++j)
            goal_state[j] = solution[static_cast<Eigen::Index>(j)];

          goal_states->addState(goal_state);
        }

        auto redundant_solutions = tesseract::kinematics::getRedundantSolutions<double>(
            solution, limits.joint_limits, manip.getRedundancyCapableJointIndices());
        for (const auto& rs : redundant_solutions)
        {
          ompl::base::ScopedState<> goal_state(simple_setup.getStateSpace());
          for (unsigned j = 0; j < dof; ++j)
            goal_state[j] = rs[static_cast<Eigen::Index>(j)];

          goal_states->addState(goal_state);
        }
      }
    }
  };

  addStatesForSeed(has_wp_seed ? seed : Eigen::VectorXd::Zero(dof));
  if (has_wp_seed && !goal_states->hasStates() && !seed.isZero(0.0))
    addStatesForSeed(Eigen::VectorXd::Zero(dof));

  if (!goal_states->hasStates())
  {
    for (std::size_t i = 0; i < contact_map_vec.size(); i++)
      for (const auto& contact_vec : contact_map_vec[i])
      {
        const auto [link1, link2] = contact_vec.first.orderedNameView();
        for (const auto& contact : contact_vec.second)
          TESSERACT_LOG_ERROR(
              "Solution: %zu  Links: {}, {}  Distance: {}", i, link1.c_str(), link2.c_str(), contact.distance);
      }
    throw std::runtime_error("In OMPLRealVectorMoveProfile: All goal states are either in collision or outside limits");
  }
  simple_setup.setGoal(goal_states);
}

void OMPLRealVectorMoveProfile::applyGoalStates(ompl::geometric::SimpleSetup& simple_setup,
                                                const Eigen::VectorXd& joint_waypoint,
                                                const tesseract::kinematics::JointGroup& manip,
                                                tesseract::collision::DiscreteContactManager& contact_checker,
                                                bool check_collision)
{
  const auto dof = manip.numJoints();

  Eigen::VectorXd solution = joint_waypoint;
  validateJointState(solution, manip, contact_checker, check_collision, "Goal");

  ompl::base::ScopedState<> goal_state(simple_setup.getStateSpace());
  for (unsigned i = 0; i < dof; ++i)
    goal_state[i] = solution[static_cast<Eigen::Index>(i)];

  simple_setup.setGoalState(goal_state);
}

void OMPLRealVectorMoveProfile::applyStartStates(ompl::geometric::SimpleSetup& simple_setup,
                                                 const tesseract::kinematics::KinGroupIKInput& ik_input,
                                                 const tesseract::kinematics::KinematicGroup& manip,
                                                 tesseract::collision::DiscreteContactManager& contact_checker,
                                                 const Eigen::VectorXd& seed)
{
  /** @todo Need to add Descartes pose sampler to ompl profile */
  const auto dof = manip.numJoints();
  tesseract::common::KinematicLimits limits = manip.getLimits();

  bool found_start_state = false;
  std::vector<tesseract::collision::ContactResultMap> contact_map_vec;

  // Seed handling mirrors applyGoalStates: waypoint seed preferentially, zero-seed second pass as
  // the fallback when the seeded pass contributes no valid start state (see the goal-side comment
  // for the full rationale).
  const bool has_wp_seed = (seed.size() == static_cast<Eigen::Index>(dof));

  auto addStatesForSeed = [&](const Eigen::VectorXd& ik_seed) {
    /** @brief Making this thread_local does not help because it is not called enough during planning */
    tesseract::kinematics::IKSolutions joint_solutions;
    manip.calcInvKin(joint_solutions, { ik_input }, ik_seed);
    contact_map_vec.reserve(contact_map_vec.size() + joint_solutions.size());

    for (Eigen::VectorXd& solution : joint_solutions)
    {
      contact_map_vec.emplace_back();

      // Check limits
      if (tesseract::common::satisfiesLimits<double>(solution, limits.joint_limits))
      {
        tesseract::common::enforceLimits<double>(solution, limits.joint_limits);
      }
      else
      {
        TESSERACT_LOG_DEBUG("In OMPLRealVectorMoveProfile: Start state has invalid bounds");
      }

      // Get discrete contact manager for testing provided start and end position
      // This is required because collision checking happens in motion validators now
      // instead of the isValid function to avoid unnecessary collision checks.
      if (!checkStateInCollision(contact_map_vec.back(), contact_checker, manip, solution))
      {
        found_start_state = true;
        {
          ompl::base::ScopedState<> start_state(simple_setup.getStateSpace());
          for (unsigned j = 0; j < dof; ++j)
            start_state[j] = solution[static_cast<Eigen::Index>(j)];

          simple_setup.addStartState(start_state);
        }

        auto redundant_solutions = tesseract::kinematics::getRedundantSolutions<double>(
            solution, limits.joint_limits, manip.getRedundancyCapableJointIndices());
        for (const auto& rs : redundant_solutions)
        {
          ompl::base::ScopedState<> start_state(simple_setup.getStateSpace());
          for (unsigned j = 0; j < dof; ++j)
            start_state[j] = rs[static_cast<Eigen::Index>(j)];

          simple_setup.addStartState(start_state);
        }
      }
    }
  };

  addStatesForSeed(has_wp_seed ? seed : Eigen::VectorXd::Zero(dof));
  if (has_wp_seed && !found_start_state && !seed.isZero(0.0))
    addStatesForSeed(Eigen::VectorXd::Zero(dof));

  if (!found_start_state)
  {
    for (std::size_t i = 0; i < contact_map_vec.size(); i++)
      for (const auto& contact_vec : contact_map_vec[i])
      {
        const auto [link1, link2] = contact_vec.first.orderedNameView();
        for (const auto& contact : contact_vec.second)
          TESSERACT_LOG_ERROR(
              "Solution: %zu  Links: {}, {}  Distance: {}", i, link1.c_str(), link2.c_str(), contact.distance);
      }
    throw std::runtime_error("In OMPLPlannerFreespaceConfig: All start states are either in collision or outside "
                             "limits");
  }
}

void OMPLRealVectorMoveProfile::applyStartStates(ompl::geometric::SimpleSetup& simple_setup,
                                                 const Eigen::VectorXd& joint_waypoint,
                                                 const tesseract::kinematics::JointGroup& manip,
                                                 tesseract::collision::DiscreteContactManager& contact_checker,
                                                 bool check_collision)
{
  const auto dof = manip.numJoints();

  Eigen::VectorXd solution = joint_waypoint;
  validateJointState(solution, manip, contact_checker, check_collision, "Start");

  ompl::base::ScopedState<> start_state(simple_setup.getStateSpace());
  for (unsigned i = 0; i < dof; ++i)
    start_state[i] = solution[static_cast<Eigen::Index>(i)];

  simple_setup.addStartState(start_state);
}

std::function<std::shared_ptr<ompl::base::StateSampler>(const ompl::base::StateSpace*)>
OMPLRealVectorMoveProfile::createStateSamplerAllocator(
    const std::shared_ptr<const tesseract::environment::Environment>& /*env*/,
    const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip) const
{
  Eigen::MatrixX2d limits = manip->getLimits().joint_limits;
  Eigen::VectorXd weights = Eigen::VectorXd::Ones(manip->numJoints());
  return [weights, limits](const ompl::base::StateSpace* state_space) -> ompl::base::StateSamplerPtr {
    return allocWeightedRealVectorStateSampler(state_space, weights, limits);
  };
}

std::unique_ptr<ompl::base::StateValidityChecker> OMPLRealVectorMoveProfile::createStateValidator(
    const ompl::geometric::SimpleSetup& /*simple_setup*/,
    const std::shared_ptr<const tesseract::environment::Environment>& /*env*/,
    const std::shared_ptr<const tesseract::kinematics::JointGroup>& /*manip*/,
    const OMPLStateExtractor& /*state_extractor*/) const
{
  return nullptr;
}

std::unique_ptr<ompl::base::StateValidityChecker> OMPLRealVectorMoveProfile::createCollisionStateValidator(
    const ompl::geometric::SimpleSetup& simple_setup,
    const std::shared_ptr<const tesseract::environment::Environment>& env,
    const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
    const OMPLStateExtractor& state_extractor) const
{
  if (collision_check_config.type == tesseract::collision::CollisionEvaluatorType::DISCRETE ||
      collision_check_config.type == tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE)
  {
    return std::make_unique<StateCollisionValidator>(
        simple_setup.getSpaceInformation(), *env, manip, contact_manager_config, state_extractor);
  }

  return nullptr;
}

std::unique_ptr<ompl::base::MotionValidator> OMPLRealVectorMoveProfile::createMotionValidator(
    const ompl::geometric::SimpleSetup& simple_setup,
    const std::shared_ptr<const tesseract::environment::Environment>& env,
    const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
    const OMPLStateExtractor& state_extractor,
    const std::shared_ptr<ompl::base::StateValidityChecker>& svc_without_collision) const
{
  if (collision_check_config.type != tesseract::collision::CollisionEvaluatorType::NONE)
  {
    if (collision_check_config.type == tesseract::collision::CollisionEvaluatorType::CONTINUOUS ||
        collision_check_config.type == tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS)
    {
      return std::make_unique<ContinuousMotionValidator>(simple_setup.getSpaceInformation(),
                                                         svc_without_collision,
                                                         *env,
                                                         manip,
                                                         contact_manager_config,
                                                         state_extractor);
    }

    // Collision checking is preformed using the state validator which this calls.
    return std::make_unique<DiscreteMotionValidator>(simple_setup.getSpaceInformation());
  }

  return nullptr;
}

std::unique_ptr<ompl::base::OptimizationObjective> OMPLRealVectorMoveProfile::createOptimizationObjective(
    const ompl::geometric::SimpleSetup& simple_setup,
    const std::shared_ptr<const tesseract::environment::Environment>& /*env*/,
    const std::shared_ptr<const tesseract::kinematics::JointGroup>& /*manip*/,
    const OMPLStateExtractor& /*state_extractor*/) const
{
  return std::make_unique<ompl::base::PathLengthOptimizationObjective>(simple_setup.getSpaceInformation());
}

bool OMPLRealVectorMoveProfile::operator==(const OMPLRealVectorMoveProfile& rhs) const
{
  bool equal = true;
  equal &= (solver_config == rhs.solver_config);
  equal &= (contact_manager_config == rhs.contact_manager_config);
  equal &= (collision_check_config == rhs.collision_check_config);
  return equal;
}

bool OMPLRealVectorMoveProfile::operator!=(const OMPLRealVectorMoveProfile& rhs) const { return !operator==(rhs); }

}  // namespace tesseract::motion_planners
