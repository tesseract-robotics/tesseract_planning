/**
 * @file tesseract_task_composer_blend_ladder_unit.cpp
 * @brief Tests of the blend, validate, degrade pipeline on the ABB IRB 2400
 *
 * @author Jelle Feringa
 * @date December 5, 2026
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
#include <Eigen/Geometry>
#include <algorithm>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <optional>
#include <vector>
#include <yaml-cpp/yaml.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/profile_plugin_factory.h>
#include <tesseract/common/types.h>
#include <tesseract/collision/types.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/environment/environment.h>
#include <tesseract/environment/commands/add_link_command.h>
#include <tesseract/geometry/impl/sphere.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/state_solver/state_solver.h>

#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/command_language/utils.h>

#include <tesseract/motion_planners/utils.h>
#include <tesseract/motion_planners/simple/blend_ladder.h>
#include <tesseract/motion_planners/simple/corner_blending.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization.h>

#include <tesseract/task_composer/task_composer_context.h>
#include <tesseract/task_composer/task_composer_data_storage.h>
#include <tesseract/task_composer/task_composer_executor.h>
#include <tesseract/task_composer/task_composer_future.h>
#include <tesseract/task_composer/task_composer_node.h>
#include <tesseract/task_composer/task_composer_node_info.h>
#include <tesseract/task_composer/task_composer_plugin_factory.h>
#include <tesseract/task_composer/task_composer_plugin_factory_utils.h>
#include <tesseract/task_composer/planning/nodes/blend_path_task.h>
#include <tesseract/task_composer/planning/nodes/discrete_contact_check_task.h>
#include <tesseract/task_composer/planning/nodes/reduce_blend_task.h>
#include <tesseract/task_composer/planning/nodes/toppra_parameterization_task.h>
#include <tesseract/task_composer/planning/profiles/blend_path_profile.h>
#include <tesseract/task_composer/planning/profiles/contact_check_profile.h>

using namespace tesseract::task_composer;
using namespace tesseract::command_language;
using tesseract::motion_planners::BlendLadderState;
using tesseract::motion_planners::BlendRung;

namespace
{
const std::vector<tesseract::common::JointId> JOINT_IDS{ "joint_1", "joint_2", "joint_3",
                                                         "joint_4", "joint_5", "joint_6" };

/** @brief The blend radius at the corner, joint-space distance */
const double RADIUS{ 0.3 };

/** @brief The collision margin of planning and validation */
const double MARGIN{ 0.01 };

/** @brief A sharp, right-angled corner: the base turns, then the shoulder tilts */
Eigen::MatrixXd cornerPolyline()
{
  Eigen::MatrixXd p(6, 3);
  p.col(0) << -0.6, 0.1, 0.1, 0, 0.6, 0;
  p.col(1) << 0.2, 0.1, 0.1, 0, 0.6, 0;
  p.col(2) << 0.2, 0.7, 0.1, 0, 0.6, 0;
  return p;
}

/** @brief A planned program of state waypoints through the columns of p */
CompositeInstruction makeProgram(const Eigen::MatrixXd& p)
{
  CompositeInstruction program(DEFAULT_PROFILE_KEY,
                               tesseract::common::ManipulatorInfo("manipulator", "base_link", "tool0"));
  for (Eigen::Index i = 0; i < p.cols(); ++i)
    program.push_back(MoveInstruction(StateWaypoint(JOINT_IDS, p.col(i)), MoveInstructionType::FREESPACE));
  return program;
}

/** @brief Profiles: blending at RADIUS, every invalid step reported at MARGIN, toppra as default */
std::shared_ptr<tesseract::common::ProfileDictionary> makeProfiles()
{
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();

  auto blend = std::make_shared<BlendPathProfile>();
  blend->radius = RADIUS;
  profiles->addProfile("BlendPathTask", DEFAULT_PROFILE_KEY, blend);

  auto contact = std::make_shared<ContactCheckProfile>();
  contact->contact_manager_config = tesseract::collision::ContactManagerConfig(MARGIN);
  contact->collision_check_config.type = tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE;
  contact->collision_check_config.longest_valid_segment_length = 0.02;
  contact->collision_check_config.exit_condition = tesseract::collision::CollisionCheckExitType::ONE_PER_STEP;
  profiles->addProfile("DiscreteContactCheckTask", DEFAULT_PROFILE_KEY, contact);
  return profiles;
}

/** @brief The environment with a sphere obstacle added */
tesseract::environment::Environment::Ptr withSphere(const tesseract::environment::Environment& env,
                                                    const Eigen::Vector3d& center,
                                                    double radius)
{
  using namespace tesseract::scene_graph;
  auto out = env.clone();
  Link link("sphere");
  auto collision = std::make_shared<Collision>();
  collision->origin = Eigen::Isometry3d::Identity();
  collision->origin.translation() = center;
  collision->geometry = std::make_shared<tesseract::geometry::Sphere>(radius);
  link.collision.push_back(collision);

  Joint joint("sphere_joint");
  joint.parent_link_id = "base_link";
  joint.child_link_id = link.getName();
  joint.type = JointType::FIXED;
  EXPECT_TRUE(out->applyCommand(std::make_shared<tesseract::environment::AddLinkCommand>(link, joint)));
  return out;
}

/** @brief The position of the tool flange at q */
Eigen::Vector3d toolPosition(const tesseract::environment::Environment& env, const Eigen::VectorXd& q)
{
  return env.getJointGroup("manipulator")->calcFwdKin(q).at(tesseract::common::LinkId("tool0")).translation();
}

/** @brief The smallest distance between the robot and the link "sphere" along a program, finely interpolated */
double sphereDistance(const tesseract::environment::Environment& env, const CompositeInstruction& program)
{
  auto manager = env.getDiscreteContactManager();
  manager->setActiveCollisionObjects(env.getJointGroup("manipulator")->getActiveLinkIds());
  manager->applyContactManagerConfig(tesseract::collision::ContactManagerConfig(1.0));
  tesseract::collision::CollisionCheckConfig config;
  config.type = tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE;
  config.longest_valid_segment_length = 0.005;
  config.exit_condition = tesseract::collision::CollisionCheckExitType::ALL;
  std::vector<tesseract::collision::ContactResultMap> contacts;
  tesseract::motion_planners::contactCheckProgram(contacts, *manager, *env.getStateSolver(), program, config);

  const tesseract::common::LinkId sphere("sphere");
  double distance = std::numeric_limits<double>::infinity();
  for (const auto& step : contacts)
    for (const auto& pair : step)
      for (const auto& result : pair.second)
        if (result.link_ids[0] == sphere || result.link_ids[1] == sphere)
          distance = std::min(distance, result.distance);
  return distance;
}

/** @brief A plugin factory for the task composer config of this source tree */
TaskComposerPluginFactory makeFactory()
{
  tesseract::common::GeneralResourceLocator locator;
  return { std::filesystem::path(TESSERACT_TASK_COMPOSER_CONFIG_FILE), locator };
}

/** @brief The outcome of running the BlendedTOPPPipeline */
struct Outcome
{
  bool successful{ false };
  CompositeInstruction program;
  std::vector<TaskComposerNodeInfo> infos;
  /** @brief The ladder state the pipeline returned, if it returned one */
  std::optional<BlendLadderState> output_ladder;

  /** @brief The info of the node of the given name, if it ran */
  std::optional<TaskComposerNodeInfo> info(const std::string& name) const
  {
    for (const auto& i : infos)
      if (i.name == name)
        return i;
    return std::nullopt;
  }

  /** @brief The ladder state reported by the last node of the ladder that ran, or the one returned at rung 0 */
  BlendLadderState ladder() const
  {
    for (int r = 5; r >= 1; --r)
      if (auto i = info("ReduceBlendRung" + std::to_string(r) + "Task"); i && i->data_storage.hasKey("ladder"))
        return i->data_storage.getData("ladder").as<BlendLadderState>();
    return output_ladder.value_or(BlendLadderState{});
  }
};

Outcome runPipeline(const tesseract::environment::Environment::Ptr& env,
                    const CompositeInstruction& program,
                    const std::shared_ptr<tesseract::common::ProfileDictionary>& profiles)
{
  TaskComposerPluginFactory factory = makeFactory();
  TaskComposerNode::UPtr task = factory.createTaskComposerNode("BlendedTOPPPipeline");
  EXPECT_TRUE(task != nullptr);

  auto data = std::make_unique<TaskComposerDataStorage>();
  data->setData("planning_input", program);
  data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env));
  data->setData("profiles", profiles);

  auto executor = factory.createTaskComposerExecutor("TaskflowExecutor");
  TaskComposerFuture::UPtr future =
      executor->run(*task, std::make_shared<TaskComposerContext>(task->getName(), std::move(data)));
  future->wait();

  Outcome outcome;
  outcome.successful = future->context->isSuccessful();
  if (future->context->data_storage->hasKey("output_data"))
    outcome.program = future->context->data_storage->getData("output_data").as<CompositeInstruction>();
  for (const auto& [uuid, info] : future->context->task_infos->getInfoMap())
    outcome.infos.push_back(info);
  if (future->context->data_storage->hasKey("blend_ladder"))
    outcome.output_ladder = future->context->data_storage->getData("blend_ladder").as<BlendLadderState>();
  return outcome;
}

/** @brief The joint positions and times of the move instructions of a program */
std::pair<Eigen::MatrixXd, Eigen::VectorXd> statesAndTimes(const CompositeInstruction& program)
{
  const auto moves = program.flatten(moveFilter);
  Eigen::MatrixXd states(6, static_cast<Eigen::Index>(moves.size()));
  Eigen::VectorXd times(static_cast<Eigen::Index>(moves.size()));
  for (std::size_t i = 0; i < moves.size(); ++i)
  {
    const auto& wp = moves[i].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    states.col(static_cast<Eigen::Index>(i)) = wp.getPosition();
    times(static_cast<Eigen::Index>(i)) = wp.getTime();
  }
  return { states, times };
}

void expectTimed(const CompositeInstruction& program)
{
  const auto [states, times] = statesAndTimes(program);
  ASSERT_GT(times.size(), 2);
  EXPECT_EQ(times(0), 0);
  for (Eigen::Index i = 1; i < times.size(); ++i)
    EXPECT_GE(times(i), times(i - 1));
  EXPECT_GT(times(times.size() - 1), 0);
}
}  // namespace

class TesseractTaskComposerBlendLadderUnit : public ::testing::Test
{
protected:
  tesseract::environment::Environment::Ptr env_;
  /** @brief The planned program; blended programs are matched to it by the identity of its move instructions */
  CompositeInstruction program_{ makeProgram(cornerPolyline()) };

  void SetUp() override
  {
    auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
    env_ = std::make_shared<tesseract::environment::Environment>();
    const std::filesystem::path urdf(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.urdf")->getFilePath());
    const std::filesystem::path srdf(
        locator->locateResource("package://tesseract/support/urdf/abb_irb2400.srdf")->getFilePath());
    ASSERT_TRUE(env_->init(urdf, srdf, locator));
  }

  /** @brief The blended program at a corner radius, before time parameterization */
  CompositeInstruction blended(double radius) const
  {
    Eigen::Vector3d radii(0, radius, 0);
    return tesseract::motion_planners::blendCorners(program_, radii);
  }
};

TEST_F(TesseractTaskComposerBlendLadderUnit, SharpCornerIsBlendedValidatedAndParameterized)  // NOLINT
{
  const auto profiles = makeProfiles();
  const Outcome outcome = runPipeline(env_, program_, profiles);

  ASSERT_TRUE(outcome.successful);
  // Rung 0 passed: no rung of the ladder ran, and the returned ladder state says so
  EXPECT_FALSE(outcome.info("ReduceBlendRung1Task").has_value());
  if (!outcome.output_ladder.has_value())
    throw std::runtime_error("no ladder state returned");
  EXPECT_EQ(outcome.output_ladder->rung, BlendRung::AS_PLANNED);
  EXPECT_NEAR(outcome.output_ladder->planned_radii(1), RADIUS, 1e-12);
  const auto check = outcome.info("ContactCheckRung0Task");
  if (!check.has_value())
    throw std::runtime_error("ContactCheckRung0Task did not run");
  EXPECT_EQ(check->return_value, 1);
  expectTimed(outcome.program);

  // The result equals blending followed by the time parameterization
  CompositeInstruction expected = blended(RADIUS);
  ASSERT_TRUE(tesseract::time_parameterization::ToppraParameterization("ToppraParameterizationTask")
                  .compute(expected, *env_, *profiles));
  const auto [states, times] = statesAndTimes(outcome.program);
  const auto [expected_states, expected_times] = statesAndTimes(expected);
  ASSERT_EQ(states.cols(), expected_states.cols());
  EXPECT_TRUE(states.isApprox(expected_states, 1e-12));
  EXPECT_TRUE(times.isApprox(expected_times, 1e-9));

  // The corner is cut: the sample standing for it lies off the corner, by less than the radius
  const auto indices = tesseract::motion_planners::getBlendedWaypointIndices(program_, outcome.program);
  const double cut = (states.col(static_cast<Eigen::Index>(indices[1])) - cornerPolyline().col(1)).norm();
  EXPECT_GT(cut, 0.01);
  EXPECT_LT(cut, RADIUS);
}

TEST_F(TesseractTaskComposerBlendLadderUnit, ObstacleInBlendForcesShrink)  // NOLINT
{
  // A sphere near the tool flange where the blend cuts the corner. Its place, from a few candidates around that point,
  // and its radius are chosen from measured distances, so the full blend comes closer than the margin while the blend
  // of half the radius and the polyline stay further away than the margin.
  const CompositeInstruction full = blended(RADIUS);
  const CompositeInstruction half = blended(RADIUS / 2);
  const CompositeInstruction polyline = blended(0);
  const auto indices = tesseract::motion_planners::getBlendedWaypointIndices(program_, full);
  const auto [full_states, full_times] = statesAndTimes(full);
  const Eigen::Vector3d cut = toolPosition(*env_, full_states.col(static_cast<Eigen::Index>(indices[1])));

  // The distances are measured to a probe sphere; a sphere of radius r at the same center is r - probe closer
  const double probe = 1e-3;
  double best_gap = 0;
  double radius = 0;
  Eigen::Vector3d center = cut;
  for (const Eigen::Vector3d& direction :
       { Eigen::Vector3d(1, -1, 1), Eigen::Vector3d(0, -1, 1), Eigen::Vector3d(1, -1, 0), Eigen::Vector3d(1, 0, 1) })
  {
    for (const double offset : { 0.075, 0.1, 0.125, 0.15 })
    {
      const Eigen::Vector3d c = cut + (offset * direction.normalized());
      const auto probe_env = withSphere(*env_, c, probe);
      const double d_full = sphereDistance(*probe_env, full);
      const double d_clear = std::min(sphereDistance(*probe_env, half), sphereDistance(*probe_env, polyline));
      const double r = probe + (0.5 * (d_full + d_clear)) - MARGIN;
      if (d_clear - d_full > best_gap && r > 0.01)
      {
        best_gap = d_clear - d_full;
        radius = r;
        center = c;
      }
    }
  }
  ASSERT_GT(best_gap, 0.01);

  const auto env = withSphere(*env_, center, radius);

  const Outcome outcome = runPipeline(env, program_, makeProfiles());
  ASSERT_TRUE(outcome.successful);
  EXPECT_EQ(outcome.info("ContactCheckRung0Task")->return_value, 0);
  ASSERT_TRUE(outcome.info("ContactCheckRung1Task").has_value());
  EXPECT_EQ(outcome.info("ContactCheckRung1Task")->return_value, 1);
  EXPECT_FALSE(outcome.info("ReduceBlendRung2Task").has_value());

  const BlendLadderState ladder = outcome.ladder();
  EXPECT_EQ(ladder.rung, BlendRung::LOCAL_REDUCE);
  ASSERT_TRUE(outcome.output_ladder.has_value());
  EXPECT_EQ(*outcome.output_ladder, ladder);
  EXPECT_NEAR(ladder.local_radii(1), RADIUS / 2, 1e-12);
  expectTimed(outcome.program);

  // Still blended at the corner, with half the radius
  const auto [states, times] = statesAndTimes(outcome.program);
  const auto [half_states, half_times] = statesAndTimes(half);
  EXPECT_TRUE(states.isApprox(half_states, 1e-12));
}

TEST_F(TesseractTaskComposerBlendLadderUnit, CollidingPolylineWalksTheLadderToFailure)  // NOLINT
{
  // A sphere on the straight middle of the first edge: every rung follows that edge, so every rung collides
  const Eigen::MatrixXd p = cornerPolyline();
  const Eigen::Vector3d center = toolPosition(*env_, 0.5 * (p.col(0) + p.col(1)));
  const auto env = withSphere(*env_, center, 0.05);

  const Outcome outcome = runPipeline(env, program_, makeProfiles());
  EXPECT_FALSE(outcome.successful);

  // Each rung fails validation and hands over to the next
  for (int r = 0; r <= 5; ++r)
  {
    const auto check = outcome.info("ContactCheckRung" + std::to_string(r) + "Task");
    if (!check.has_value())
      throw std::runtime_error("ContactCheckRung" + std::to_string(r) + "Task did not run");
    EXPECT_EQ(check->return_value, 0) << "rung " << r;
    EXPECT_FALSE(check->data_storage.getData("invalid_indices").as<std::vector<std::size_t>>().empty());
    if (r < 5)
    {
      EXPECT_TRUE(outcome.info("ReduceBlendRung" + std::to_string(r + 1) + "Task").has_value()) << "rung " << r;
    }
  }
  EXPECT_TRUE(outcome.info("ErrorTask").has_value());
  EXPECT_FALSE(outcome.info("DoneTask").has_value());

  // The ladder ends on the last rung, which stops at every waypoint
  const BlendLadderState ladder = outcome.ladder();
  EXPECT_EQ(ladder.rung, BlendRung::PER_EDGE_GLOBAL);
  EXPECT_TRUE(ladder.offending_edges[0]);
  const auto rung5 = outcome.info("ReduceBlendRung5Task");
  if (!rung5.has_value())
    throw std::runtime_error("ReduceBlendRung5Task did not run");
  EXPECT_NE(rung5->status_message.find("1 stops"), std::string::npos) << rung5->status_message;
}

TEST_F(TesseractTaskComposerBlendLadderUnit, RestToRestStopsAtTheGivenSamples)  // NOLINT
{
  // The per-edge rungs parameterize from rest to rest between the stops
  const CompositeInstruction program = blended(0);
  const auto indices = tesseract::motion_planners::getBlendedWaypointIndices(program_, program);

  auto data = std::make_unique<TaskComposerDataStorage>();
  data->setData("input_data", program);
  data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
  data->setData("profiles", makeProfiles());
  data->setData("rest_indices", std::vector<std::size_t>{ indices[1] });
  auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));

  YAML::Node config = YAML::Load("conditional: true\n"
                                 "inputs:\n"
                                 "  program: input_data\n"
                                 "  environment: environment\n"
                                 "  profiles: profiles\n"
                                 "  rest_indices: rest_indices\n"
                                 "outputs:\n"
                                 "  program: output_data\n");
  ToppraParameterizationTask task("abc", config, makeFactory());
  EXPECT_EQ(task.run(*context), 1);

  const auto output = context->data_storage->getData("output_data").as<CompositeInstruction>();
  expectTimed(output);
  const auto moves = output.flatten(moveFilter);
  const auto& corner = moves[indices[1]].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
  EXPECT_NEAR(corner.getVelocity().norm(), 0, 1e-9);
  const auto& before = moves[indices[1] - 1].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
  EXPECT_LT(before.getTime(), corner.getTime());
}

TEST_F(TesseractTaskComposerBlendLadderUnit, NodeConstruction)  // NOLINT
{
  TaskComposerPluginFactory factory = makeFactory();
  {
    // A node whose outputs are all optional keeps its output mappings when created through its plugin factory
    YAML::Node config = YAML::Load("conditional: true\n"
                                   "inputs:\n"
                                   "  program: output_data\n"
                                   "  environment: environment\n"
                                   "  profiles: profiles\n"
                                   "outputs:\n"
                                   "  invalid_indices: invalid_indices_rung0\n");
    auto task = TaskComposerTaskFactory<DiscreteContactCheckTask>{}.create("abc", config, factory);
    ASSERT_TRUE(task != nullptr);
    EXPECT_EQ(task->getOutputPortMappings().single(DiscreteContactCheckTask::OUTPUT_INVALID_INDICES_PORT),
              "invalid_indices_rung0");
    EXPECT_EQ(task->getInputPortMappings().size(), 3);
  }
  {
    BlendPathTask task;
    EXPECT_EQ(task.getName(), "BlendPathTask");
    EXPECT_TRUE(task.isConditional());
  }
  {
    YAML::Node config = YAML::Load("conditional: true\n"
                                   "rung: 4\n"
                                   "inputs:\n"
                                   "  program: input_data\n"
                                   "  blended_program: output_data\n"
                                   "  profiles: profiles\n"
                                   "  ladder: blend_ladder\n"
                                   "outputs:\n"
                                   "  program: output_data\n"
                                   "  ladder: blend_ladder\n");
    ReduceBlendTask task("abc", config, factory);
    EXPECT_EQ(task.getRung(), BlendRung::PER_EDGE_LOCAL);
  }
  {
    YAML::Node config = YAML::Load("conditional: true\n"
                                   "rung: 0\n"
                                   "inputs:\n"
                                   "  program: input_data\n"
                                   "  blended_program: output_data\n"
                                   "  profiles: profiles\n"
                                   "  ladder: blend_ladder\n"
                                   "outputs:\n"
                                   "  program: output_data\n"
                                   "  ladder: blend_ladder\n");
    EXPECT_ANY_THROW(std::make_unique<ReduceBlendTask>("abc", config, factory));  // NOLINT
  }
  {
    YAML::Node config = YAML::Load("radius: 0.2\n"
                                   "max_step: 0.02\n"
                                   "reduction_factor: 0.25\n");
    tesseract::common::ProfilePluginFactory plugin_factory;
    BlendPathProfile profile(config, plugin_factory);
    EXPECT_NEAR(profile.radius, 0.2, 1e-12);
    EXPECT_NEAR(profile.blend_options.max_step, 0.02, 1e-12);
    EXPECT_NEAR(profile.ladder_options.reduction_factor, 0.25, 1e-12);
    EXPECT_NE(profile, BlendPathProfile());
    EXPECT_ANY_THROW(BlendPathProfile(YAML::Load("radius: -1"), plugin_factory));  // NOLINT
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
