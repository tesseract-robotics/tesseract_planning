/**
 * @file online_planning_example.cpp
 * @brief This example demonstrates using trajopt to plan in an "online" manner. As the environment is changed (using
 * the joint state publisher), the system will attempt to avoid collisions with the moving object and follow the moving
 * target
 *
 * Note: If the target moves too quickly the solver can get stuck in an infeasible point. That is the nature of how the
 * solver is working. Higher level intelligence, a larger step size, or changing the target to a cost can solve that
 * problem.
 *
 * @author Matthew Powelson
 * @date June 9, 2020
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
#include <Eigen/Geometry>
#include <tesseract/common/logging.h>
#include <boost/uuid/random_generator.hpp>

#include <trajopt_common/collision_types.h>

#include <trajopt_sqp/qp_problem.h>
#include <trajopt_sqp/ifopt_qp_problem.h>
#include <trajopt_sqp/trajopt_qp_problem.h>
#include <trajopt_sqp/trust_region_sqp_solver.h>
#include <trajopt_sqp/types.h>

#include <trajopt_ifopt/constraints/cartesian_position_constraint.h>
#include <trajopt_ifopt/constraints/joint_position_constraint.h>
#include <trajopt_ifopt/constraints/joint_velocity_constraint.h>
#include <trajopt_ifopt/constraints/collision/discrete_collision_constraint.h>
#include <trajopt_ifopt/constraints/collision/discrete_collision_evaluators.h>
#include <trajopt_ifopt/constraints/collision/continuous_collision_constraint.h>
#include <trajopt_ifopt/constraints/collision/continuous_collision_evaluators.h>
#include <trajopt_ifopt/constraints/inverse_kinematics_constraint.h>
#include <trajopt_ifopt/variable_sets/nodes_variables.h>
#include <trajopt_ifopt/variable_sets/node.h>
#include <trajopt_ifopt/variable_sets/var.h>
#include <trajopt_ifopt/costs/squared_cost.h>
#include <trajopt_ifopt/costs/absolute_cost.h>
#include <trajopt_ifopt/utils/ifopt_utils.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/examples/online_planning_example.h>

#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_default_solver_profile.h>

#include <tesseract/common/joint_state.h>

#include <tesseract/kinematics/kinematic_group.h>

#include <tesseract/state_solver/state_solver.h>

#include <tesseract/environment/environment.h>

#include <tesseract/visualization/visualization.h>
#include <tesseract/visualization/markers/axis_marker.h>

using namespace tesseract::environment;
using namespace tesseract::scene_graph;
using namespace tesseract::collision;
using namespace tesseract::visualization;

namespace tesseract::examples
{
OnlinePlanningExample::OnlinePlanningExample(std::shared_ptr<tesseract::environment::Environment> env,
                                             std::shared_ptr<tesseract::visualization::Visualization> plotter,
                                             int steps,
                                             double box_size,
                                             bool update_start_state,
                                             bool use_continuous)
  : Example(std::move(env), std::move(plotter))
  , steps_(steps)
  , box_size_(box_size)
  , update_start_state_(update_start_state)
  , use_continuous_(use_continuous)
  , current_trajectory_uuid_(boost::uuids::random_generator()())
{
  // Extract necessary kinematic information
  manip_ = env_->getKinematicGroup("manipulator");

  // Initialize the trajectory
  current_trajectory_ = tesseract::common::TrajArray::Zero(steps_, 10);
  joint_ids_ = { "gantry_axis_1", "gantry_axis_2", "joint_1", "joint_2",       "joint_3",
                 "joint_4",       "joint_5",       "joint_6", "human_x_joint", "human_y_joint" };

  target_pose_delta_ = Eigen::Isometry3d::Identity();
  target_pose_base_frame_ = Eigen::Isometry3d::Identity();
}

void OnlinePlanningExample::updateState(const std::vector<tesseract::common::JointId>& joint_ids,
                                        const std::vector<double>& joint_values)
{
  // Set the environment state to update the collision model
  env_->setState(joint_ids,
                 Eigen::Map<const Eigen::VectorXd>(joint_values.data(), static_cast<long>(joint_values.size())));

  // Update current_trajectory_ so the live trajectory will be visualized correctly
  for (Eigen::Index i = 0; i < current_trajectory_.rows(); i++)
  {
    current_trajectory_.block(i, 8, 1, 2) << joint_values[8], joint_values[9];
  }

  // Update the target location
  if (target_pose_constraint_)
  {
    target_pose_delta_ = Eigen::Isometry3d::Identity();
    //    target_pose_delta_.translate(
    //        Eigen::Vector3d(joint_state->position[10], joint_state->position[11], joint_state->position[12]));
    target_pose_constraint_->setTargetPose(target_pose_base_frame_ * target_pose_delta_);

    if (plotter_ != nullptr)
    {
      plotter_->clear();
      tesseract::visualization::AxisMarker am(target_pose_base_frame_ * target_pose_delta_);
      am.setScale(Eigen::Vector3d::Constant(0.3));
      plotter_->plotMarker(am);
    }
  }
}

void OnlinePlanningExample::toggleRealtime(bool enable)
{
  realtime_running_ = enable;
  if (realtime_running_)
    onlinePlan();
}

bool OnlinePlanningExample::run()
{
  if (plotter_ != nullptr)  // NOLINT
    plotter_->waitForInput("Press enter to setup the problem");

  setupProblem();

  if (plotter_ != nullptr)
    plotter_->waitForInput("Press enter to run live\n Then use the joint state publisher gui to move the human_x/y "
                           "joints or the target_x/y/z joints");

  realtime_running_ = true;
  onlinePlan();

  return true;
}

bool OnlinePlanningExample::setupProblem(const std::vector<Eigen::VectorXd>& initial_trajectory)
{
  // 1) Add Variables
  Eigen::MatrixX2d joint_limits_eigen = manip_->getLimits().joint_limits;
  Eigen::VectorXd current_position = env_->getCurrentJointValues(manip_->getJointIds());
  const std::vector<trajopt_ifopt::Bounds> bounds = trajopt_ifopt::toBounds(manip_->getLimits().joint_limits);
  //  Eigen::VectorXd home_position = Eigen::VectorXd::Zero(manip_->numJoints());
  Eigen::VectorXd target_joint_position(manip_->numJoints());
  target_joint_position << 5.5, 3, 0, 0, 0, 0, 0, 0;

  std::vector<std::unique_ptr<trajopt_ifopt::Node>> nodes;
  std::vector<std::shared_ptr<const trajopt_ifopt::Var>> vars;
  std::vector<Eigen::VectorXd> initial_states;
  if (initial_trajectory.empty())
    initial_states = trajopt_ifopt::interpolate(current_position, target_joint_position, steps_);
  else
    initial_states = initial_trajectory;

  const std::vector<std::string> joint_names = tesseract::common::toNames(manip_->getJointIds());
  for (std::size_t ind = 0; ind < static_cast<std::size_t>(steps_); ind++)
  {
    nodes.push_back(std::make_unique<trajopt_ifopt::Node>("Joint_Position_" + std::to_string(ind)));
    vars.push_back(nodes.back()->addVar("position", joint_names, initial_states[ind], bounds));
  }
  auto variables = std::make_shared<trajopt_ifopt::NodesVariables>("joint_trajectory", std::move(nodes));

  // 2) Create the problem
  nlp_ = std::make_shared<trajopt_sqp::TrajOptQPProblem>(variables);

  // 3) Add costs and constraints
  // Add the home position as a joint position constraint
  {
    //    auto home_position = Eigen::VectorXd::Zero(8);
    Eigen::VectorXd coeffs = Eigen::VectorXd::Constant(manip_->numJoints(), 5);
    auto home_constraint =
        std::make_shared<trajopt_ifopt::JointPosConstraint>(current_position, vars[0], coeffs, "Home_Position");
    nlp_->addConstraintSet(home_constraint);
  }
  // Add the target pose constraint for the final step
  {
    target_pose_base_frame_ = manip_->calcFwdKin(target_joint_position).at("tool0");
    std::cout << "Target Joint Position: " << target_joint_position.transpose() << "\n";
    std::cout << "Target TF:\n" << target_pose_base_frame_.matrix() << "\n";

    target_pose_constraint_ = std::make_shared<trajopt_ifopt::CartPosConstraint>(
        vars.back(), manip_, "tool0", "world", Eigen::Isometry3d::Identity(), target_pose_base_frame_);
    nlp_->addConstraintSet(target_pose_constraint_);
  }
  // Add joint velocity cost for all timesteps
  {
    Eigen::VectorXd vel_target = Eigen::VectorXd::Zero(8);
    auto vel_constraint = std::make_shared<trajopt_ifopt::JointVelConstraint>(
        vel_target, vars, Eigen::VectorXd::Ones(1), "JointVelocity");
    nlp_->addCostSet(vel_constraint, trajopt_sqp::CostPenaltyType::kSquared);
  }
  // Add a collision cost for all steps
  double margin_coeff = 10;
  double margin = 0.1;
  trajopt_common::TrajOptCollisionConfig collision_config(margin, margin_coeff);
  collision_config.collision_check_config.contact_request.type = tesseract::collision::ContactTestType::ALL;
  collision_config.collision_check_config.type =
      use_continuous_ ? CollisionEvaluatorType::LVS_DISCRETE : CollisionEvaluatorType::DISCRETE;
  collision_config.collision_margin_buffer = 0.10;

  if (use_continuous_)
  {
    std::array<bool, 2> vars_fixed{ true, false };
    for (std::size_t i = 1; i < static_cast<std::size_t>(steps_); i++)
    {
      auto collision_evaluator =
          std::make_shared<trajopt_ifopt::LVSDiscreteCollisionEvaluator>(manip_, env_, collision_config, true);

      std::array<std::shared_ptr<const trajopt_ifopt::Var>, 2> position_vars = { vars[i - 1], vars[i] };
      auto collision_constraint =
          std::make_shared<trajopt_ifopt::ContinuousCollisionConstraint>(collision_evaluator,
                                                                         position_vars,
                                                                         vars_fixed[0],
                                                                         vars_fixed[1],
                                                                         collision_config.max_num_cnt,
                                                                         false,
                                                                         "LVSDiscreteCollision_" + std::to_string(i));
      //    nlp_->addCostSet(collision_constraint, trajopt_sqp::CostPenaltyType::HINGE);
      nlp_->addConstraintSet(collision_constraint);

      vars_fixed = { false, false };
    }
  }
  else
  {
    for (std::size_t i = 1; i < static_cast<std::size_t>(steps_); i++)
    {
      auto collision_evaluator =
          std::make_shared<trajopt_ifopt::SingleTimestepCollisionEvaluator>(manip_, env_, collision_config, true);

      auto collision_constraint =
          std::make_shared<trajopt_ifopt::DiscreteCollisionConstraint>(collision_evaluator,
                                                                       vars[i],
                                                                       collision_config.max_num_cnt,
                                                                       false,
                                                                       "SingleTimestepCollision_" + std::to_string(i));
      //    nlp_->addCostSet(collision_constraint, trajopt_sqp::CostPenaltyType::HINGE);
      nlp_->addConstraintSet(collision_constraint);
    }
  }

  nlp_->setup();
  nlp_->print();

  return true;
}

// Convert to joint trajectory
tesseract::common::JointTrajectory getJointTrajectory(boost::uuids::uuid uuid,
                                                      const std::vector<tesseract::common::JointId>& joint_ids,
                                                      const tesseract::common::TrajArray& current_trajectory)
{
  tesseract::common::JointTrajectory joint_traj;
  joint_traj.uuid = uuid;
  joint_traj.reserve(static_cast<std::size_t>(current_trajectory.rows()));
  double total_time = 0;
  for (long i = 0; i < current_trajectory.rows(); ++i)
  {
    tesseract::common::JointState js(joint_ids, current_trajectory.row(i));
    js.time = total_time;
    joint_traj.push_back(js);
    total_time += 0.1;
  }
  return joint_traj;
}

void OnlinePlanningExample::updateAndPlotTrajectory(const Eigen::VectorXd& solution_vals)
{
  // Update manipulator joint values
  Eigen::Map<const tesseract::common::TrajArray> trajectory(solution_vals.data(), steps_, 8);
  current_trajectory_.block(0, 0, steps_, 8) = trajectory;

  // Convert to joint trajectory
  tesseract::common::JointTrajectory joint_traj =
      getJointTrajectory(current_trajectory_uuid_, joint_ids_, current_trajectory_);
  player_.setTrajectory(joint_traj);

  // Display Results
  if (plotter_ != nullptr)
  {
    auto state_solver = env_->getStateSolver();
    plotter_->plotTrajectory(joint_traj, *state_solver);
  }
}

bool OnlinePlanningExample::onlinePlan()
{
  // Setup Solver
  // Solve with the QP solver the TrajOpt Ifopt planner defaults to; QP-level output stays off in the online loop
  std::unique_ptr<trajopt_sqp::TrustRegionSQPSolver> solver =
      tesseract::motion_planners::createTrajOptIfoptDefaultSolverProfile()->create(false);

  // Adjust this to be larger to adapt quicker but more jerkily
  //  solver->init(qp_problem);
  solver->verbose = true;
  solver->solve(nlp_);
  Eigen::VectorXd x = solver->getResults().best_var_vals;
  updateAndPlotTrajectory(x);
  if (plotter_ != nullptr)
    plotter_->waitForInput("View global trajectory. Hit enter to run online planner.");

  solver->params.initial_trust_box_size = box_size_;
  solver->init(nlp_);

  tesseract::common::getLogger()->set_level(spdlog::level::info);

  // Without a visualizer nothing can call toggleRealtime(false), so cap the number of online iterations
  constexpr int max_headless_iterations = 20;
  int online_iteration = 0;

  using namespace std::chrono;
  auto user_input_start = steady_clock::now();
  auto prev_start = steady_clock::now();
  while (realtime_running_)
  {
    if (plotter_ == nullptr && online_iteration++ >= max_headless_iterations)
    {
      realtime_running_ = false;
      break;
    }

    auto start = steady_clock::now();
    auto dt = 0.01 * std::chrono::duration<double>(start - prev_start).count();
    prev_start = start;

    // Calculate current position of the robot and update environment current state
    if (update_start_state_)
    {
      tesseract::common::JointState state = player_.setCurrentDuration(dt);
      std::vector<Eigen::VectorXd> init_trajectory;
      Eigen::VectorXd time_state = Eigen::VectorXd::LinSpaced(steps_, dt, player_.trajectoryDurationEnd());
      for (Eigen::Index t = 0; t < steps_; t++)
      {
        tesseract::common::JointState state = player_.setCurrentDuration(time_state(t));  // NOLINT
        init_trajectory.emplace_back(state.position.head(manip_->numJoints()));
      }

      env_->setState(state.joint_ids, state.position);

      // Setup problem again which should use a new start state
      setupProblem(init_trajectory);
    }

    // TODO Figure out why this is needed. The commented code below this should be enough to reset
    {  // Setup problem again
      Eigen::Map<const tesseract::common::TrajArray> trajectory(x.data(), steps_, 8);
      std::vector<Eigen::VectorXd> init_trajectory(static_cast<std::size_t>(steps_));
      for (Eigen::Index i = 0; i < steps_; ++i)
        init_trajectory[static_cast<std::size_t>(i)] = trajectory.row(i);

      setupProblem(init_trajectory);
    }

    //    nlp_->setVariables(x.data());
    //    nlp_->setup();

    // Reset the box size because now the trust region loop is being ran and it can go to zero
    solver->params.initial_trust_box_size = box_size_;

    // Initialize the solver
    solver->init(nlp_);

    // Loop over the updates because the visualization is slow
    int num_steps = 1;
    for (int i = 0; i < num_steps; i++)
    {
      // Step the SQP Solver
      // This will convexify cost and constraints and run the trust region loop
      solver->stepSQPSolver();

      /** @todo Should check status here and maybe solve global plan again */

      // Update the results
      x = solver->getResults().best_var_vals;

      // Rest box size because now the trust region loop is being ran and it can go to zero
      solver->setBoxSize(box_size_);
    }

    auto stop = steady_clock::now();
    auto duration = duration_cast<microseconds>(stop - start) / static_cast<double>(num_steps);

    // Update manipulator joint values and plot trajectory
    updateAndPlotTrajectory(x);

    // Wait for user input every 10 seconds to allow viewing the trajectory
    if (plotter_ != nullptr && std::chrono::duration<double>(steady_clock::now() - user_input_start).count() > 10)
    {
      plotter_->waitForInput("Pausing to allow viewing of trajectory. Hit enter to continue online planner.");
      user_input_start = steady_clock::now();
    }

    nlp_->setVariables(x.data());
    std::string message =
        "Solver Frequency (Hz): " + std::to_string(1.0 / static_cast<double>(duration.count()) * 1000000.) +
        "\nCost: " + std::to_string(nlp_->getTotalExactCost()) + "\n";
    std::cout << message;
  }

  return true;
}

}  // namespace tesseract::examples
