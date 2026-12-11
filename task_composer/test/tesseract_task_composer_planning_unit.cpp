#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <memory>
#include <boost/algorithm/string.hpp>
#include <tesseract/common/logging.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/planning/nodes/blend_path_task.h>
#include <tesseract/task_composer/planning/nodes/continuous_contact_check_task.h>
#include <tesseract/task_composer/planning/nodes/discrete_contact_check_task.h>
#include <tesseract/task_composer/planning/nodes/format_as_input_task.h>
#include <tesseract/task_composer/planning/nodes/format_as_result_task.h>
#include <tesseract/task_composer/planning/nodes/format_planning_input_task.h>
#include <tesseract/task_composer/planning/nodes/kinematic_limits_check_task.h>
#include <tesseract/task_composer/planning/nodes/min_length_task.h>
#include <tesseract/task_composer/planning/nodes/fix_state_bounds_task.h>
#include <tesseract/task_composer/planning/nodes/fix_state_collision_task.h>
#include <tesseract/task_composer/planning/nodes/profile_switch_task.h>
#include <tesseract/task_composer/planning/nodes/update_end_state_task.h>
#include <tesseract/task_composer/planning/nodes/update_start_and_end_state_task.h>
#include <tesseract/task_composer/planning/nodes/update_start_state_task.h>
#include <tesseract/task_composer/planning/nodes/upsample_trajectory_task.h>
#include <tesseract/task_composer/planning/nodes/iterative_spline_parameterization_task.h>
#include <tesseract/task_composer/planning/nodes/constant_tcp_speed_parameterization_task.h>
#include <tesseract/task_composer/planning/nodes/time_optimal_parameterization_task.h>
#include <tesseract/task_composer/planning/nodes/ruckig_trajectory_smoothing_task.h>
#ifdef TESSERACT_TASK_COMPOSER_HAS_TOPPRA
#include <tesseract/task_composer/planning/nodes/toppra_parameterization_task.h>
#endif
#include <tesseract/task_composer/planning/nodes/motion_planner_task.hpp>
#include <tesseract/task_composer/planning/nodes/raster_motion_task.h>
#include <tesseract/task_composer/planning/nodes/raster_only_motion_task.h>
#include <tesseract/task_composer/planning/nodes/reduce_blend_task.h>

#include <tesseract/task_composer/planning/profiles/blend_path_profile.h>
#include <tesseract/task_composer/planning/profiles/contact_check_profile.h>
#include <tesseract/task_composer/planning/profiles/fix_state_bounds_profile.h>
#include <tesseract/task_composer/planning/profiles/fix_state_collision_profile.h>
#include <tesseract/task_composer/planning/profiles/kinematic_limits_check_profile.h>
#include <tesseract/task_composer/planning/profiles/min_length_profile.h>
#include <tesseract/task_composer/planning/profiles/profile_switch_profile.h>
#include <tesseract/task_composer/planning/profiles/upsample_trajectory_profile.h>

#include <tesseract/task_composer/planning/cereal_serialization.h>

#include <tesseract/motion_planners/trajopt/trajopt_motion_planner.h>

#include <tesseract/task_composer/task_composer_context.h>
#include <tesseract/task_composer/task_composer_executor.h>
#include <tesseract/task_composer/task_composer_future.h>
#include <tesseract/task_composer/task_composer_log.h>
#include <tesseract/task_composer/task_composer_plugin_factory.h>
#include <tesseract/task_composer/task_composer_plugin_factory_utils.h>
#include <tesseract/task_composer/cereal_serialization.h>
#include <tesseract/task_composer/test_suite/test_programs.hpp>

#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/utils.h>
#include <tesseract/command_language/cereal_serialization.h>

#include <tesseract/common/types.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/joint_state.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/profile_plugin_factory.h>
#include <tesseract/common/property_tree.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/common/serialization.h>

#include <tesseract/environment/environment.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/state_solver/state_solver.h>
#include <tesseract/motion_planners/utils.h>
#include <tesseract/motion_planners/simple/blend_ladder.h>
#include <tesseract/motion_planners/simple/corner_blending.h>

using namespace tesseract::task_composer;
using namespace tesseract::command_language;
using namespace tesseract::motion_planners;

TEST(TesseractTaskComposerPlanningSchemaUnit, ConstructionSchemaTests)  // NOLINT
{
  {
    auto schema = MotionPlannerTask<TrajOptMotionPlanner>::schema();
    EXPECT_TRUE(schema
                    .applyConfig(YAML::Load("inputs: {program: input, environment: environment, profiles: "
                                            "profiles}\noutputs: "
                                            "{program: output}"))
                    .empty());
    EXPECT_TRUE(schema.at("format_result_as_input").as<bool>());
  }

  {
    auto schema = MotionPlannerTask<TrajOptMotionPlanner>::schema();
    EXPECT_TRUE(schema
                    .applyConfig(YAML::Load("inputs: {program: input, environment: environment, profiles: profiles}\n"
                                            "outputs: {program: output}\n"
                                            "format_result_as_input: false"))
                    .empty());
    EXPECT_FALSE(schema.at("format_result_as_input").as<bool>());
  }

  {
    auto schema = RasterMotionTask::schema();
    const auto errors = schema.applyConfig(YAML::Load("{}"));
    EXPECT_TRUE(std::any_of(errors.cbegin(), errors.cend(), [](const std::string& error) {
      return error.find("freespace") != std::string::npos;
    }));
    EXPECT_TRUE(std::any_of(errors.cbegin(), errors.cend(), [](const std::string& error) {
      return error.find("raster") != std::string::npos;
    }));
    EXPECT_TRUE(std::any_of(errors.cbegin(), errors.cend(), [](const std::string& error) {
      return error.find("transition") != std::string::npos;
    }));
  }

  {
    auto schema = RasterOnlyMotionTask::schema();
    const auto errors = schema.applyConfig(YAML::Load("{}"));
    EXPECT_TRUE(std::any_of(errors.cbegin(), errors.cend(), [](const std::string& error) {
      return error.find("raster") != std::string::npos;
    }));
    EXPECT_TRUE(std::any_of(errors.cbegin(), errors.cend(), [](const std::string& error) {
      return error.find("transition") != std::string::npos;
    }));
  }
}

/**
 * @brief Collects Tesseract messages logged at debug level for the enclosing scope
 *
 * The log level is process global, so the scope must hold only synchronous single-threaded work.
 */
class ScopedDebugCapture
{
public:
  ScopedDebugCapture() : logger_(tesseract::common::getLogger()), previous_level_(logger_->level())
  {
    logger_->set_level(spdlog::level::debug);
    handler_id_ = tesseract::common::addLogRecordHandler(
        [this](const tesseract::common::LogRecord& record) { messages_.push_back(record.message); });
  }
  ~ScopedDebugCapture()
  {
    tesseract::common::removeLogRecordHandler(handler_id_);
    logger_->set_level(previous_level_);
  }
  ScopedDebugCapture(const ScopedDebugCapture&) = delete;
  ScopedDebugCapture& operator=(const ScopedDebugCapture&) = delete;
  ScopedDebugCapture(ScopedDebugCapture&&) = delete;
  ScopedDebugCapture& operator=(ScopedDebugCapture&&) = delete;

  /** @brief Returns the first captured message containing the substring, or an empty string if there is none */
  std::string find(const std::string& substring) const
  {
    for (const std::string& message : messages_)
    {
      if (message.find(substring) != std::string::npos)
        return message;
    }
    return {};
  }

private:
  std::shared_ptr<spdlog::logger> logger_;
  spdlog::level::level_enum previous_level_;
  tesseract::common::LogRecordHandlerId handler_id_{ 0 };
  std::vector<std::string> messages_;
};

class TesseractTaskComposerPlanningUnit : public ::testing::Test
{
protected:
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

/**
 * @brief The invalid step indices of a contact check that collects every contact, for comparison with a task's
 * @param manager The contact manager to check with
 * @param env The environment
 * @param manip The manipulator info
 * @param program The program to check
 * @param config The collision check config; its exit condition is set to ALL
 * @param margin The default collision margin
 */
template <typename ManagerPtr>
std::vector<std::size_t> allInvalidStepIndices(const ManagerPtr& manager,
                                               const tesseract::environment::Environment& env,
                                               const tesseract::common::ManipulatorInfo& manip,
                                               const CompositeInstruction& program,
                                               tesseract::collision::CollisionCheckConfig config,
                                               double margin)
{
  manager->setActiveCollisionObjects(env.getJointGroup(manip.manipulator)->getActiveLinkIds());
  manager->applyContactManagerConfig(tesseract::collision::ContactManagerConfig(margin));
  config.exit_condition = tesseract::collision::CollisionCheckExitType::ALL;
  std::vector<tesseract::collision::ContactResultMap> contacts;
  const tesseract::collision::ContactTrajectoryResults results =
      tesseract::motion_planners::contactCheckProgram(contacts, *manager, *env.getStateSolver(), program, config);
  return tesseract::motion_planners::getInvalidStepIndices(results);
}

/** @brief Run a contact check task on the example program with a profile of the given margin and relaxation */
template <typename TaskType>
std::pair<int, TaskComposerNodeInfo> runContactCheckTask(const tesseract::environment::Environment::Ptr& env,
                                                         tesseract::collision::CollisionEvaluatorType type,
                                                         double margin,
                                                         double margin_relaxation)
{
  const std::string name = "TaskComposerContactCheckTaskMarginRelaxationTests";
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  auto profile = std::make_unique<ContactCheckProfile>();
  profile->contact_manager_config = tesseract::collision::ContactManagerConfig(margin);
  profile->collision_check_config.type = type;
  profile->margin_relaxation = margin_relaxation;
  profiles->addProfile(name, DEFAULT_PROFILE_KEY, std::move(profile));

  auto data = std::make_unique<TaskComposerDataStorage>();
  data->setData("input_data", test_suite::jointInterpolateExampleProgramABB());
  data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env));
  data->setData("profiles", profiles);
  auto context = std::make_shared<TaskComposerContext>(name, std::move(data));
  TaskType task(name, "input_data", "environment", "profiles", true);
  const int result = task.run(*context);
  auto node_info = context->task_infos->getInfo(task.getUUID());
  if (!node_info.has_value())
    throw std::runtime_error("failed");
  return { result, *node_info };
}

/** @brief Expect the indices to be strictly increasing */
void expectStrictlyIncreasing(const std::vector<std::size_t>& indices)
{
  EXPECT_TRUE(std::adjacent_find(indices.begin(), indices.end(), [](std::size_t a, std::size_t b) { return a >= b; }) ==
              indices.end());
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerContinuousContactCheckTaskTests)  // NOLINT
{
  {  // Construction
    ContinuousContactCheckTask task;
    EXPECT_EQ(task.getName(), "ContinuousContactCheckTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    ContinuousContactCheckTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(ContinuousContactCheckTask::INPUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(ContinuousContactCheckTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getInputPortMappings().single(ContinuousContactCheckTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 0);
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs: [input_data, input_data1])";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<ContinuousContactCheckTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<ContinuousContactCheckTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB());
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context =
        std::make_shared<TaskComposerContext>("TaskComposerContinuousContactCheckTaskTests", std::move(data));
    ContinuousContactCheckTask task(
        "TaskComposerContinuousContactCheckTaskTests", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());

    tesseract::common::testSerialization<TaskComposerNodeInfo>(*node_info,
                                                               "TaskComposerContinuousContactCheckNodeInfoTests");
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context =
        std::make_shared<TaskComposerContext>("TaskComposerContinuousContactCheckTaskTests", std::move(data));
    ContinuousContactCheckTask task(
        "TaskComposerContinuousContactCheckTaskTests", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing environment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB());
    data->setData("profiles", profiles);
    auto context =
        std::make_shared<TaskComposerContext>("TaskComposerContinuousContactCheckTaskTests", std::move(data));
    ContinuousContactCheckTask task(
        "TaskComposerContinuousContactCheckTaskTests", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB());
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context =
        std::make_shared<TaskComposerContext>("TaskComposerContinuousContactCheckTaskTests", std::move(data));
    ContinuousContactCheckTask task(
        "TaskComposerContinuousContactCheckTaskTests", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure collision
    ScopedDebugCapture debug_log;

    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();

    auto profile = std::make_unique<ContactCheckProfile>();
    profile->contact_manager_config = tesseract::collision::ContactManagerConfig(1.5);
    profile->collision_check_config.type = tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS;
    profile->collision_check_config.exit_condition = tesseract::collision::CollisionCheckExitType::ONE_PER_STEP;
    profiles->addProfile("TaskComposerContinuousContactCheckTaskTests", DEFAULT_PROFILE_KEY, std::move(profile));

    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB());
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context =
        std::make_shared<TaskComposerContext>("TaskComposerContinuousContactCheckTaskTests", std::move(data));
    ContinuousContactCheckTask task(
        "TaskComposerContinuousContactCheckTaskTests", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, 0);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(node_info->data_storage.getData("contact_results")
                  .as<std::vector<tesseract::collision::ContactResultMap>>()
                  .empty(),
              false);

    // With ONE_PER_STEP every invalid step is reported, in order, the same as a check that collects every contact
    const auto invalid_indices = node_info->data_storage.getData("invalid_indices").as<std::vector<std::size_t>>();
    EXPECT_FALSE(invalid_indices.empty());
    expectStrictlyIncreasing(invalid_indices);
    tesseract::collision::CollisionCheckConfig check_config = ContactCheckProfile().collision_check_config;
    check_config.type = tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS;
    EXPECT_EQ(invalid_indices,
              allInvalidStepIndices(env_->getContinuousContactManager(),
                                    *env_,
                                    manip_,
                                    test_suite::jointInterpolateExampleProgramABB(),
                                    check_config,
                                    1.5));
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());

    // The report identifies the joints by name, not by the numeric value behind the id
    const std::string report = debug_log.find("Continuous collision detected at step");
    ASSERT_FALSE(report.empty());
    for (const tesseract::common::JointId& joint_id : env_->getGroupJointIds(manip_.manipulator))
      EXPECT_NE(report.find(joint_id.name()), std::string::npos);
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerDiscreteContactCheckTaskTests)  // NOLINT
{
  {  // Construction
    DiscreteContactCheckTask task;
    EXPECT_EQ(task.getName(), "DiscreteContactCheckTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    DiscreteContactCheckTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(DiscreteContactCheckTask::INPUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(DiscreteContactCheckTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getInputPortMappings().single(DiscreteContactCheckTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 0);
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs: [input_data, input_data1])";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<DiscreteContactCheckTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<DiscreteContactCheckTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB());
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("TaskComposerDiscreteContactCheckTaskTests", std::move(data));
    DiscreteContactCheckTask task(
        "TaskComposerDiscreteContactCheckTaskTests", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());

    tesseract::common::testSerialization<TaskComposerNodeInfo>(*node_info,
                                                               "TaskComposerDiscreteContactCheckNodeInfoTests");
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("TaskComposerDiscreteContactCheckTaskTests", std::move(data));
    DiscreteContactCheckTask task(
        "TaskComposerDiscreteContactCheckTaskTests", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing environment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB());
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("TaskComposerDiscreteContactCheckTaskTests", std::move(data));
    DiscreteContactCheckTask task(
        "TaskComposerDiscreteContactCheckTaskTests", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB());
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("TaskComposerDiscreteContactCheckTaskTests", std::move(data));
    DiscreteContactCheckTask task(
        "TaskComposerDiscreteContactCheckTaskTests", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure collision
    ScopedDebugCapture debug_log;

    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();

    auto profile = std::make_unique<ContactCheckProfile>();
    profile->contact_manager_config = tesseract::collision::ContactManagerConfig(1.5);
    profile->collision_check_config.type = tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE;
    profile->collision_check_config.exit_condition = tesseract::collision::CollisionCheckExitType::ONE_PER_STEP;
    profiles->addProfile("TaskComposerDiscreteContactCheckTaskTests", DEFAULT_PROFILE_KEY, std::move(profile));

    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB());
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("TaskComposerDiscreteContactCheckTaskTests", std::move(data));
    DiscreteContactCheckTask task(
        "TaskComposerDiscreteContactCheckTaskTests", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, 0);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(node_info->data_storage.getData("contact_results")
                  .as<std::vector<tesseract::collision::ContactResultMap>>()
                  .empty(),
              false);

    // With ONE_PER_STEP every invalid step is reported, in order, the same as a check that collects every contact
    const auto invalid_indices = node_info->data_storage.getData("invalid_indices").as<std::vector<std::size_t>>();
    EXPECT_FALSE(invalid_indices.empty());
    expectStrictlyIncreasing(invalid_indices);
    tesseract::collision::CollisionCheckConfig check_config = ContactCheckProfile().collision_check_config;
    check_config.type = tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE;
    EXPECT_EQ(invalid_indices,
              allInvalidStepIndices(env_->getDiscreteContactManager(),
                                    *env_,
                                    manip_,
                                    test_suite::jointInterpolateExampleProgramABB(),
                                    check_config,
                                    1.5));
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());

    // The report identifies the joints by name, not by the numeric value behind the id
    const std::string report = debug_log.find("Discrete collision detected at step");
    ASSERT_FALSE(report.empty());
    for (const tesseract::common::JointId& joint_id : env_->getGroupJointIds(manip_.manipulator))
      EXPECT_NE(report.find(joint_id.name()), std::string::npos);
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerFormatAsInputTaskTests)  // NOLINT
{
  {  // Construction
    FormatAsInputTask task;
    EXPECT_EQ(task.getName(), "FormatAsInputTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             pre_planning_program: input_data
                             post_planning_program: output_data
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    FormatAsInputTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 2);
    EXPECT_EQ(task.getInputPortMappings().single(FormatAsInputTask::INPUT_PRE_PLANNING_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(FormatAsInputTask::INPUT_POST_PLANNING_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(FormatAsInputTask::OUTPUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsInputTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             pre_planning_program: input_data
                             post_planning_program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsInputTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsInputTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             pre_planning_program: input_data
                             post_planning_program: output_data
                           outputs:
                             program: output_data
                             extra: extra)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsInputTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             pre_planning_program: input_data
                             post_planning_program: output_data
                             extra: extra
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsInputTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("output_data", test_suite::jointInterpolateExampleProgramABB(false));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FormatAsInputTask task("abc", "input_data", "output_data", "output_data2", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_EQ(context->data_storage->getData("output_data2"), context->data_storage->getData("input_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Test run method with cartesian in input
    auto data = std::make_unique<TaskComposerDataStorage>();
    auto input_program = test_suite::jointInterpolateExampleProgramABB(true);

    // Modify to have cartesian waypoint
    MoveInstructionPoly last = input_program.back().as<MoveInstructionPoly>();
    const auto& jwp = last.getWaypoint().as<JointWaypointPoly>();
    CartesianWaypoint cwp{ Eigen::Isometry3d::Identity() };
    cwp.setSeed(tesseract::common::JointState(jwp.getJointIds(), jwp.getPosition()));
    last.getWaypoint() = CartesianWaypointPoly(cwp);
    input_program.back() = last;
    EXPECT_EQ(input_program.size(), 2);

    // Set input data
    data->setData("input_data", input_program);
    data->setData("output_data", test_suite::jointInterpolateExampleProgramABB(false));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FormatAsInputTask task("abc", "input_data", "output_data", "output_data2", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_EQ(context->data_storage->getData("output_data2"), context->data_storage->getData("input_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Test run method with unconstraint joint waypoint
    auto data = std::make_unique<TaskComposerDataStorage>();
    auto input_program = test_suite::jointInterpolateExampleProgramABB(true);

    // Modify to have unconstrained joint waypoint
    auto& jwp = input_program.back().as<MoveInstructionPoly>().getWaypoint().as<JointWaypointPoly>();
    jwp.setIsConstrained(false);

    // Set input data
    data->setData("input_data", input_program);
    data->setData("output_data", test_suite::jointInterpolateExampleProgramABB(false));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FormatAsInputTask task("abc", "input_data", "output_data", "output_data2", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_EQ(context->data_storage->getData("output_data2"), context->data_storage->getData("input_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Test run method with input is state waypoints
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("output_data", test_suite::jointInterpolateExampleProgramABB(false));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FormatAsInputTask task("abc", "input_data", "output_data", "output_data2", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_EQ(context->data_storage->getData("output_data2"), context->data_storage->getData("input_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("output_data", test_suite::jointInterpolateExampleProgramABB(false));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FormatAsInputTask task("abc", "input_data", "output_data", "output_data2", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data [1]
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FormatAsInputTask task("abc", "input_data", "output_data", "output_data2", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure inputs are not the same size
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("output_data", test_suite::freespaceExampleProgramABB());
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FormatAsInputTask task("abc", "input_data", "output_data", "output_data2", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, 0);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerFormatAsInputTaskReordersTolerances)  // NOLINT
{
  // joint_1/joint_2 in pre-planning (formatted) order; post-planning reverses to joint_2/joint_1.
  std::vector<tesseract::common::JointId> orig_ids = { "joint_1", "joint_2" };
  std::vector<tesseract::common::JointId> post_ids = { "joint_2", "joint_1" };

  // Pre-planning program: one toleranced JointWaypoint in orig_ids order.
  JointWaypoint jwp_pre(orig_ids, Eigen::Vector2d(10.0, 20.0), Eigen::Vector2d(-0.1, -0.2), Eigen::Vector2d(0.3, 0.4));
  MoveInstruction mi_pre(JointWaypointPoly(jwp_pre), MoveInstructionType::FREESPACE, "freespace_profile");
  CompositeInstruction ci_pre;
  ci_pre.push_back(mi_pre);

  // Post-planning program: same move but in post_ids order with new positions.
  JointWaypoint jwp_post(post_ids, Eigen::Vector2d(99.0, 88.0));
  MoveInstruction mi_post(JointWaypointPoly(jwp_post), MoveInstructionType::FREESPACE, "freespace_profile");
  CompositeInstruction ci_post;
  ci_post.push_back(mi_post);

  auto data = std::make_unique<TaskComposerDataStorage>();
  data->setData("pre_key", ci_pre);
  data->setData("post_key", ci_post);
  auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
  FormatAsInputTask task("abc", "pre_key", "post_key", "out_key", true);
  EXPECT_EQ(task.run(*context), 1);
  auto node_info = context->task_infos->getInfo(task.getUUID());
  if (!node_info.has_value())
    throw std::runtime_error("failed");

  EXPECT_TRUE(node_info.has_value());
  EXPECT_EQ(node_info->return_value, 1);

  auto ci_out_poly = context->data_storage->getData("out_key");
  const auto& ci_out = ci_out_poly.as<CompositeInstruction>();
  auto moves = ci_out.flatten();
  ASSERT_EQ(moves.size(), 1U);
  const auto& jwp_out = moves[0].get().as<MoveInstructionPoly>().getWaypoint().as<JointWaypointPoly>();

  EXPECT_EQ(jwp_out.getJointIds(), post_ids);
  EXPECT_TRUE(jwp_out.getPosition().isApprox(Eigen::Vector2d(99.0, 88.0)));
  // After reorder, joint_2's tolerance (index 1) should be first, joint_1's (index 0) second.
  EXPECT_TRUE(jwp_out.getLowerTolerance().isApprox(Eigen::Vector2d(-0.2, -0.1)));
  EXPECT_TRUE(jwp_out.getUpperTolerance().isApprox(Eigen::Vector2d(0.4, 0.3)));
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerFormatAsResultTaskTests)  // NOLINT
{
  {  // Construction
    FormatAsResultTask task;
    EXPECT_EQ(task.getName(), "FormatAsResultTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             programs: [input_data]
                           outputs:
                             programs: [output_data])";
    YAML::Node config = YAML::Load(str);
    FormatAsResultTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 1);
    EXPECT_EQ(task.getInputPortMappings().multiple(FormatAsResultTask::INOUT_PROGRAMS_PORT),
              std::vector<std::string>{ "input_data" });
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().multiple(FormatAsResultTask::INOUT_PROGRAMS_PORT),
              std::vector<std::string>{ "output_data" });
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsResultTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             programs: [input_data])";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsResultTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             programs: [output_data])";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsResultTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             programs: input_data
                           outputs:
                             programs: [output_data])";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsResultTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             programs: [input_data]
                             extra: extra
                           outputs:
                             programs: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsResultTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             programs: [input_data]
                             extra: extra
                           outputs:
                             programs: [output_data])";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsResultTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             programs: [input_data]
                           outputs:
                             programs: [output_data]
                             extra: extra)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatAsResultTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    auto data = std::make_unique<TaskComposerDataStorage>();
    CompositeInstruction compare = test_suite::jointInterpolateExampleProgramABB(false);
    CompositeInstruction input_data = test_suite::jointInterpolateExampleProgramABB(true);
    input_data.setUUID(compare.getUUID());
    for (std::size_t i = 0; i < compare.size(); ++i)
      input_data.at(i).as<MoveInstructionPoly>().setUUID(compare.at(i).as<MoveInstructionPoly>().getUUID());

    data->setData("input_data", input_data);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    std::vector<std::string> input_storage_keys{ "input_data" };
    std::vector<std::string> output_storage_keys{ "output_data" };
    FormatAsResultTask task("abc", input_storage_keys, output_storage_keys, true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_EQ(context->data_storage->getData("output_data"), compare);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data [0]
    auto data = std::make_unique<TaskComposerDataStorage>();
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    std::vector<std::string> input_storage_keys{ "input_data" };
    std::vector<std::string> output_storage_keys{ "output_data" };
    FormatAsResultTask task("abc", input_storage_keys, output_storage_keys, true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);  // Indicates an exception was thrown
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerMinLengthTaskTests)  // NOLINT
{
  {  // Construction
    MinLengthTask task;
    EXPECT_EQ(task.getName(), "MinLengthTask");
    EXPECT_EQ(task.isConditional(), false);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    MinLengthTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(MinLengthTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(MinLengthTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getInputPortMappings().single(MinLengthTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(MinLengthTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<MinLengthTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<MinLengthTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<MinLengthTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    MinLengthTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_GE(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 10);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    MinLengthTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing environment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    MinLengthTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    MinLengthTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerFormatPlanningInputTaskTests)  // NOLINT
{
  {  // Construction
    FormatPlanningInputTask task;
    EXPECT_EQ(task.getName(), "FormatPlanningInputTask");
    EXPECT_EQ(task.isConditional(), false);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    FormatPlanningInputTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 2);
    EXPECT_EQ(task.getInputPortMappings().single(FormatPlanningInputTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(FormatPlanningInputTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(MinLengthTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatPlanningInputTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatPlanningInputTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FormatPlanningInputTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    auto data = std::make_unique<TaskComposerDataStorage>();
    auto input_data = test_suite::jointInterpolateExampleProgramABB(true);
    data->setData("input_data", input_data);
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FormatPlanningInputTask task("abc", "input_data", "environment", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_GE(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), input_data.size());
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FormatPlanningInputTask task("abc", "input_data", "environment", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing environment data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FormatPlanningInputTask task("abc", "input_data", "environment", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerFixStateBoundsTaskTests)  // NOLINT
{
  {  // Construction
    FixStateBoundsTask task;
    EXPECT_EQ(task.getName(), "FixStateBoundsTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    FixStateBoundsTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(FixStateBoundsTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(FixStateBoundsTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getInputPortMappings().single(FixStateBoundsTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(FixStateBoundsTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FixStateBoundsTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FixStateBoundsTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FixStateBoundsTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FixStateBoundsTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->data_storage->hasKey("output_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Test run method empty composite
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    auto program = test_suite::jointInterpolateExampleProgramABB(true);
    program.clear();
    data->setData("input_data", program);
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FixStateBoundsTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->data_storage->hasKey("output_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FixStateBoundsTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing environment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FixStateBoundsTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FixStateBoundsTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerFixStateCollisionTaskTests)  // NOLINT
{
  {  // Construction
    FixStateCollisionTask task;
    EXPECT_EQ(task.getName(), "FixStateCollisionTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    FixStateCollisionTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(FixStateCollisionTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(FixStateCollisionTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getInputPortMappings().single(FixStateCollisionTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(FixStateCollisionTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FixStateCollisionTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FixStateCollisionTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<FixStateCollisionTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FixStateCollisionTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->data_storage->hasKey("output_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());

    tesseract::common::testSerialization<TaskComposerNodeInfo>(*node_info,
                                                               "TaskComposerFixStateCollisionNodeInfoTests");
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FixStateCollisionTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing environment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FixStateCollisionTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    FixStateCollisionTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerKinematicLimitsCheckTaskTests)  // NOLINT
{
  {  // Construction
    KinematicLimitsCheckTask task;
    EXPECT_EQ(task.getName(), "KinematicLimitsCheckTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: false
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    KinematicLimitsCheckTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), false);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(KinematicLimitsCheckTask::INPUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(KinematicLimitsCheckTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getInputPortMappings().single(KinematicLimitsCheckTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 0);
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<KinematicLimitsCheckTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<KinematicLimitsCheckTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<KinematicLimitsCheckTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<KinematicLimitsCheckTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    KinematicLimitsCheckTask task("abc", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    KinematicLimitsCheckTask task("abc", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing environment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    KinematicLimitsCheckTask task("abc", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    KinematicLimitsCheckTask task("abc", "input_data", "environment", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerProfileSwitchTaskTests)  // NOLINT
{
  {  // Construction
    ProfileSwitchTask task;
    EXPECT_EQ(task.getName(), "ProfileSwitchTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    ProfileSwitchTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 2);
    EXPECT_EQ(task.getInputPortMappings().single(ProfileSwitchTask::INPUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(ProfileSwitchTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 0);
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<ProfileSwitchTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ProfileSwitchTask task("abc", "input_data", "profiles", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ProfileSwitchTask task("abc", "input_data", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ProfileSwitchTask task("abc", "input_data", "profiles", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerUpdateEndStateTaskTests)  // NOLINT
{
  {  // Construction
    UpdateEndStateTask task("abc", "input_data", "next_data", "output_data", false);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), false);
    EXPECT_EQ(task.getInputPortMappings().size(), 2);
    EXPECT_EQ(task.getInputPortMappings().single(UpdateEndStateTask::INPUT_CURRENT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(UpdateEndStateTask::INPUT_NEXT_PROGRAM_PORT), "next_data");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(UpdateEndStateTask::OUTPUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction
    UpdateEndStateTask task("abc", "next_data", "output_data", true);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 2);
    EXPECT_EQ(task.getInputPortMappings().single(UpdateEndStateTask::INPUT_CURRENT_PROGRAM_PORT), task.getUUIDString());
    EXPECT_EQ(task.getInputPortMappings().single(UpdateEndStateTask::INPUT_NEXT_PROGRAM_PORT), "next_data");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(UpdateEndStateTask::OUTPUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Test run method
    Eigen::VectorXd end_position;
    end_position.resize(6);
    end_position << 1, 2, 3, 4, 5, 6;

    auto input_program = test_suite::jointInterpolateExampleProgramABB(true);
    auto next_program = test_suite::jointInterpolateExampleProgramABB(false);
    next_program.front().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().setPosition(end_position);
    EXPECT_NE(getJointPosition(input_program.back().as<MoveInstructionPoly>().getWaypoint()),
              getJointPosition(next_program.front().as<MoveInstructionPoly>().getWaypoint()));

    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", input_program);
    data->setData("next_data", next_program);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpdateEndStateTask task("abc", "input_data", "next_data", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    auto output_program = context->data_storage->getData("output_data").as<CompositeInstruction>();
    EXPECT_EQ(output_program.back().getUUID(), input_program.back().getUUID());
    EXPECT_EQ(output_program.back().as<MoveInstructionPoly>().getWaypoint().isStateWaypoint(), true);
    EXPECT_EQ(getJointPosition(output_program.back().as<MoveInstructionPoly>().getWaypoint()),
              getJointPosition(next_program.front().as<MoveInstructionPoly>().getWaypoint()));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("next_data", test_suite::jointInterpolateExampleProgramABB(false));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpdateEndStateTask task("abc", "input_data", "next_data", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing next data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpdateEndStateTask task("abc", "input_data", "next_data", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerUpdateStartStateTaskTests)  // NOLINT
{
  {  // Construction
    UpdateStartStateTask task("abc", "input_data", "prev_data", "output_data", false);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), false);
    EXPECT_EQ(task.getInputPortMappings().size(), 2);
    EXPECT_EQ(task.getInputPortMappings().single(UpdateStartStateTask::INPUT_CURRENT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(UpdateStartStateTask::INPUT_PREVIOUS_PROGRAM_PORT), "prev_data");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(UpdateStartStateTask::OUTPUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction
    UpdateStartStateTask task("abc", "prev_data", "output_data", true);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 2);
    EXPECT_EQ(task.getInputPortMappings().single(UpdateStartStateTask::INPUT_CURRENT_PROGRAM_PORT),
              task.getUUIDString());
    EXPECT_EQ(task.getInputPortMappings().single(UpdateStartStateTask::INPUT_PREVIOUS_PROGRAM_PORT), "prev_data");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(UpdateStartStateTask::OUTPUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Test run method
    Eigen::VectorXd start_position;
    start_position.resize(6);
    start_position << 1, 2, 3, 4, 5, 6;

    auto input_program = test_suite::jointInterpolateExampleProgramABB(true);
    auto prev_program = test_suite::jointInterpolateExampleProgramABB(false);
    prev_program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().setPosition(start_position);
    EXPECT_NE(getJointPosition(input_program.front().as<MoveInstructionPoly>().getWaypoint()),
              getJointPosition(prev_program.back().as<MoveInstructionPoly>().getWaypoint()));

    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", input_program);
    data->setData("prev_data", prev_program);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpdateStartStateTask task("abc", "input_data", "prev_data", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    auto output_program = context->data_storage->getData("output_data").as<CompositeInstruction>();
    EXPECT_EQ(output_program.front().getUUID(), input_program.front().getUUID());
    EXPECT_EQ(output_program.front().as<MoveInstructionPoly>().getWaypoint().isStateWaypoint(), true);
    EXPECT_EQ(getJointPosition(output_program.front().as<MoveInstructionPoly>().getWaypoint()),
              getJointPosition(prev_program.back().as<MoveInstructionPoly>().getWaypoint()));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("prev_data", test_suite::jointInterpolateExampleProgramABB(false));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpdateStartStateTask task("abc", "input_data", "prev_data", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing prev data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpdateStartStateTask task("abc", "input_data", "prev_data", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerUpdateStartAndEndStateTaskTests)  // NOLINT
{
  {  // Construction
    UpdateStartAndEndStateTask task("abc", "input_data", "prev_data", "next_data", "output_data", false);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), false);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(UpdateStartAndEndStateTask::INPUT_CURRENT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(UpdateStartAndEndStateTask::INPUT_PREVIOUS_PROGRAM_PORT), "prev_data");
    EXPECT_EQ(task.getInputPortMappings().single(UpdateStartAndEndStateTask::INPUT_NEXT_PROGRAM_PORT), "next_data");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(UpdateStartAndEndStateTask::OUTPUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction
    UpdateStartAndEndStateTask task("abc", "prev_data", "next_data", "output_data", true);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(UpdateStartAndEndStateTask::INPUT_CURRENT_PROGRAM_PORT),
              task.getUUIDString());
    EXPECT_EQ(task.getInputPortMappings().single(UpdateStartAndEndStateTask::INPUT_PREVIOUS_PROGRAM_PORT), "prev_data");
    EXPECT_EQ(task.getInputPortMappings().single(UpdateStartAndEndStateTask::INPUT_NEXT_PROGRAM_PORT), "next_data");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(UpdateStartAndEndStateTask::OUTPUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Test run method
    Eigen::VectorXd start_position, end_position;
    start_position.resize(6);
    end_position.resize(6);
    start_position << 1, 2, 3, 4, 5, 6;
    end_position << 6, 5, 4, 3, 2, 1;

    auto input_program = test_suite::jointInterpolateExampleProgramABB(true);
    auto prev_program = test_suite::jointInterpolateExampleProgramABB(false);
    auto next_program = test_suite::jointInterpolateExampleProgramABB(false);
    prev_program.back().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().setPosition(start_position);
    EXPECT_NE(getJointPosition(input_program.front().as<MoveInstructionPoly>().getWaypoint()),
              getJointPosition(prev_program.back().as<MoveInstructionPoly>().getWaypoint()));
    next_program.front().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>().setPosition(end_position);
    EXPECT_NE(getJointPosition(input_program.back().as<MoveInstructionPoly>().getWaypoint()),
              getJointPosition(next_program.front().as<MoveInstructionPoly>().getWaypoint()));

    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", input_program);
    data->setData("prev_data", prev_program);
    data->setData("next_data", next_program);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpdateStartAndEndStateTask task("abc", "input_data", "prev_data", "next_data", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    auto output_program = context->data_storage->getData("output_data").as<CompositeInstruction>();
    EXPECT_EQ(output_program.front().getUUID(), input_program.front().getUUID());
    EXPECT_EQ(output_program.front().as<MoveInstructionPoly>().getWaypoint().isStateWaypoint(), true);
    EXPECT_EQ(getJointPosition(output_program.front().as<MoveInstructionPoly>().getWaypoint()),
              getJointPosition(prev_program.back().as<MoveInstructionPoly>().getWaypoint()));
    EXPECT_EQ(output_program.back().getUUID(), input_program.back().getUUID());
    EXPECT_EQ(output_program.back().as<MoveInstructionPoly>().getWaypoint().isStateWaypoint(), true);
    EXPECT_EQ(getJointPosition(output_program.back().as<MoveInstructionPoly>().getWaypoint()),
              getJointPosition(next_program.front().as<MoveInstructionPoly>().getWaypoint()));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("next_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("prev_data", test_suite::jointInterpolateExampleProgramABB(false));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpdateStartAndEndStateTask task("abc", "input_data", "prev_data", "next_data", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing prev data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("next_data", test_suite::jointInterpolateExampleProgramABB(false));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpdateStartAndEndStateTask task("abc", "input_data", "prev_data", "next_data", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing next data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("prev_data", test_suite::jointInterpolateExampleProgramABB(false));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpdateStartAndEndStateTask task("abc", "input_data", "prev_data", "next_data", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerUpsampleTrajectoryTaskTests)  // NOLINT
{
  {  // Construction
    UpsampleTrajectoryTask task;
    EXPECT_EQ(task.getName(), "UpsampleTrajectoryTask");
    EXPECT_EQ(task.isConditional(), false);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             profiles: profiles
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    UpsampleTrajectoryTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 2);
    EXPECT_EQ(task.getInputPortMappings().single(UpsampleTrajectoryTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(UpsampleTrajectoryTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(UpsampleTrajectoryTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<UpsampleTrajectoryTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<UpsampleTrajectoryTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<UpsampleTrajectoryTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpsampleTrajectoryTask task("abc", "input_data", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_EQ(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpsampleTrajectoryTask task("abc", "input_data", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    UpsampleTrajectoryTask task("abc", "input_data", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerIterativeSplineParameterizationTaskTests)  // NOLINT
{
  {  // Construction
    IterativeSplineParameterizationTask task;
    EXPECT_EQ(task.getName(), "IterativeSplineParameterizationTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           add_points: true)";
    YAML::Node config = YAML::Load(str);
    IterativeSplineParameterizationTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(IterativeSplineParameterizationTask::INOUT_PROGRAM_PORT),
              "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(IterativeSplineParameterizationTask::INPUT_ENVIRONMENT_PORT),
              "environment");
    EXPECT_EQ(task.getInputPortMappings().single(IterativeSplineParameterizationTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(IterativeSplineParameterizationTask::INOUT_PROGRAM_PORT),
              "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(std::make_unique<IterativeSplineParameterizationTask>("abc", config["config"], factory));
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(std::make_unique<IterativeSplineParameterizationTask>("abc", config["config"], factory));
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(std::make_unique<IterativeSplineParameterizationTask>("abc", config["config"], factory));
  }

  {  // Test run method
    // Create input data
    auto data = std::make_unique<TaskComposerDataStorage>();
    {
      auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
      auto data2 = std::make_unique<TaskComposerDataStorage>();
      data2->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
      data2->setData("profiles", profiles);
      auto context = std::make_shared<TaskComposerContext>("abc", std::move(data2));
      UpsampleTrajectoryTask task("abc", "input_data", "profiles", "output_data", true);
      EXPECT_EQ(task.run(*context), 1);
      data->setData("input_data", context->data_storage->getData("output_data"));
      EXPECT_EQ(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);
    }
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    IterativeSplineParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_EQ(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    auto program = test_suite::jointInterpolateExampleProgramABB(false);
    program.clear();
    data->setData("input_data", program);
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    IterativeSplineParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->data_storage->hasKey("output_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    IterativeSplineParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing enviroment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    IterativeSplineParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    IterativeSplineParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerConstantTCPSpeedParameterizationTaskTests)  // NOLINT
{
  {  // Construction
    ConstantTCPSpeedParameterizationTask task;
    EXPECT_EQ(task.getName(), "ConstantTCPSpeedParameterizationTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    ConstantTCPSpeedParameterizationTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(ConstantTCPSpeedParameterizationTask::INOUT_PROGRAM_PORT),
              "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(ConstantTCPSpeedParameterizationTask::INPUT_ENVIRONMENT_PORT),
              "environment");
    EXPECT_EQ(task.getInputPortMappings().single(ConstantTCPSpeedParameterizationTask::INPUT_PROFILES_PORT),
              "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(ConstantTCPSpeedParameterizationTask::INOUT_PROGRAM_PORT),
              "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(std::make_unique<ConstantTCPSpeedParameterizationTask>("abc", config["config"], factory));
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(std::make_unique<ConstantTCPSpeedParameterizationTask>("abc", config["config"], factory));
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(std::make_unique<ConstantTCPSpeedParameterizationTask>("abc", config["config"], factory));
  }

  {  // Test run method
    // Create input data
    auto data = std::make_unique<TaskComposerDataStorage>();
    {
      auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
      auto data2 = std::make_unique<TaskComposerDataStorage>();
      data2->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
      data2->setData("profiles", profiles);
      auto context = std::make_shared<TaskComposerContext>("abc", std::move(data2));
      UpsampleTrajectoryTask task("abc", "input_data", "profiles", "output_data", true);
      EXPECT_EQ(task.run(*context), 1);
      data->setData("input_data", context->data_storage->getData("output_data"));
      EXPECT_EQ(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);
    }
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ConstantTCPSpeedParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_EQ(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    auto program = test_suite::jointInterpolateExampleProgramABB(false);
    program.clear();
    data->setData("input_data", program);
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ConstantTCPSpeedParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->data_storage->hasKey("output_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ConstantTCPSpeedParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing enviroment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ConstantTCPSpeedParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ConstantTCPSpeedParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerTimeOptimalParameterizationTaskTests)  // NOLINT
{
  {  // Construction
    TimeOptimalParameterizationTask task;
    EXPECT_EQ(task.getName(), "TimeOptimalParameterizationTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    TimeOptimalParameterizationTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(TimeOptimalParameterizationTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(TimeOptimalParameterizationTask::INPUT_ENVIRONMENT_PORT),
              "environment");
    EXPECT_EQ(task.getInputPortMappings().single(TimeOptimalParameterizationTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(TimeOptimalParameterizationTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<TimeOptimalParameterizationTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                             manip_info: manip_info
                             composite_profile_remapping: composite_profile_remapping
                             move_profile_remapping: move_profile_remapping)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<TimeOptimalParameterizationTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<TimeOptimalParameterizationTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    // Create input data
    auto data = std::make_unique<TaskComposerDataStorage>();
    {
      auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
      auto data2 = std::make_unique<TaskComposerDataStorage>();
      data2->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
      data2->setData("profiles", profiles);
      auto context = std::make_shared<TaskComposerContext>("abc", std::move(data2));
      UpsampleTrajectoryTask task("abc", "input_data", "profiles", "output_data", true);
      EXPECT_EQ(task.run(*context), 1);
      data->setData("input_data", context->data_storage->getData("output_data"));
      EXPECT_EQ(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);
    }
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    TimeOptimalParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_EQ(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());

    tesseract::common::testSerialization<TaskComposerNodeInfo>(*node_info,
                                                               "TaskComposerTimeOptimalParameterizationNodeInfoTests");
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    auto program = test_suite::jointInterpolateExampleProgramABB(false);
    program.clear();
    data->setData("input_data", program);
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    TimeOptimalParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->data_storage->hasKey("output_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    TimeOptimalParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing environment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    TimeOptimalParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    TimeOptimalParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

#ifdef TESSERACT_TASK_COMPOSER_HAS_TOPPRA
TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerToppraParameterizationTaskTests)  // NOLINT
{
  {  // Construction
    ToppraParameterizationTask task;
    EXPECT_EQ(task.getName(), "ToppraParameterizationTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    ToppraParameterizationTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(ToppraParameterizationTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(ToppraParameterizationTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getInputPortMappings().single(ToppraParameterizationTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(ToppraParameterizationTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<ToppraParameterizationTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                             manip_info: manip_info
                             composite_profile_remapping: composite_profile_remapping
                             move_profile_remapping: move_profile_remapping)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<ToppraParameterizationTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<ToppraParameterizationTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    // Create input data
    auto data = std::make_unique<TaskComposerDataStorage>();
    {
      auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
      auto data2 = std::make_unique<TaskComposerDataStorage>();
      data2->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
      data2->setData("profiles", profiles);
      auto context = std::make_shared<TaskComposerContext>("abc", std::move(data2));
      UpsampleTrajectoryTask task("abc", "input_data", "profiles", "output_data", true);
      EXPECT_EQ(task.run(*context), 1);
      data->setData("input_data", context->data_storage->getData("output_data"));
      EXPECT_EQ(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);
    }
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ToppraParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_EQ(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());

    tesseract::common::testSerialization<TaskComposerNodeInfo>(*node_info,
                                                               "TaskComposerToppraParameterizationNodeInfoTests");
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    auto program = test_suite::jointInterpolateExampleProgramABB(false);
    program.clear();
    data->setData("input_data", program);
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ToppraParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->data_storage->hasKey("output_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ToppraParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing environment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ToppraParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    ToppraParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // The status message states how far the limits are used, and a program too sparse to parameterize fails
    std::vector<tesseract::common::JointId> joint_ids = { "joint_1", "joint_2", "joint_3",
                                                          "joint_4", "joint_5", "joint_6" };
    auto corner_program = [&joint_ids](int steps_per_leg) {
      CompositeInstruction program(DEFAULT_PROFILE_KEY,
                                   tesseract::common::ManipulatorInfo("manipulator", "base_link", "tool0"));
      for (int i = 0; i <= 2 * steps_per_leg; ++i)
      {
        Eigen::VectorXd position = Eigen::VectorXd::Zero(6);
        position(0) = static_cast<double>(std::min(i, steps_per_leg)) / steps_per_leg;
        position(1) = static_cast<double>(std::max(i - steps_per_leg, 0)) / steps_per_leg;
        program.push_back(MoveInstruction(StateWaypoint{ joint_ids, position }, MoveInstructionType::FREESPACE));
      }
      return program;
    };

    for (const bool dense : { true, false })
    {
      auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
      auto data = std::make_unique<TaskComposerDataStorage>();
      data->setData("input_data", corner_program(dense ? 100 : 1));
      data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
      data->setData("profiles", profiles);
      auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
      ToppraParameterizationTask task("abc", "input_data", "environment", "profiles", "output_data", true);
      EXPECT_EQ(task.run(*context), dense ? 1 : 0);
      auto node_info = context->task_infos->getInfo(task.getUUID());
      if (!node_info.has_value())
        throw std::runtime_error("failed");

      EXPECT_EQ(node_info->return_value, dense ? 1 : 0);
      EXPECT_EQ(node_info->status_code, dense ? 1 : 0);
      EXPECT_EQ(node_info->status_message.find("is used") != std::string::npos, dense);
      EXPECT_TRUE(context->data_storage->hasKey("output_data"));
    }
  }
}
#endif  // TESSERACT_TASK_COMPOSER_HAS_TOPPRA

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerRuckigTrajectorySmoothingTaskTests)  // NOLINT
{
  {  // Construction
    RuckigTrajectorySmoothingTask task;
    EXPECT_EQ(task.getName(), "RuckigTrajectorySmoothingTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    RuckigTrajectorySmoothingTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(RuckigTrajectorySmoothingTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(RuckigTrajectorySmoothingTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getInputPortMappings().single(RuckigTrajectorySmoothingTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(RuckigTrajectorySmoothingTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<RuckigTrajectorySmoothingTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                             manip_info: manip_info
                             composite_profile_remapping: composite_profile_remapping
                             move_profile_remapping: move_profile_remapping)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<RuckigTrajectorySmoothingTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<RuckigTrajectorySmoothingTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    // Create input data
    auto data = std::make_unique<TaskComposerDataStorage>();
    {
      auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
      auto data2 = std::make_unique<TaskComposerDataStorage>();
      data2->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
      data2->setData("profiles", profiles);
      auto context = std::make_shared<TaskComposerContext>("abc", std::move(data2));
      UpsampleTrajectoryTask task("abc", "input_data", "profiles", "output_data", true);
      EXPECT_EQ(task.run(*context), 1);
      EXPECT_EQ(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);

      auto data3 = std::make_unique<TaskComposerDataStorage>();
      data3->setData("input_data", context->data_storage->getData("output_data"));
      data3->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
      data3->setData("profiles", profiles);
      auto context2 = std::make_shared<TaskComposerContext>("abc", std::move(data3));
      TimeOptimalParameterizationTask task2("abc", "input_data", "environment", "profiles", "output_data", true);
      EXPECT_EQ(task2.run(*context2), 1);
      data->setData("input_data", context2->data_storage->getData("output_data"));
      EXPECT_EQ(context2->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);
    }
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    RuckigTrajectorySmoothingTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_EQ(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 18);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Test run method
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    auto program = test_suite::jointInterpolateExampleProgramABB(false);
    program.clear();
    data->setData("input_data", program);
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    RuckigTrajectorySmoothingTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->data_storage->hasKey("output_data"));
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    RuckigTrajectorySmoothingTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing environment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    RuckigTrajectorySmoothingTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    RuckigTrajectorySmoothingTask task("abc", "input_data", "environment", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerMotionPlannerTaskTests)  // NOLINT
{
  {  // Construction
    MotionPlannerTask<TrajOptMotionPlanner> task;
    EXPECT_FALSE(task.getName().empty());
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           format_result_as_input: false)";
    YAML::Node config = YAML::Load(str);
    MotionPlannerTask<TrajOptMotionPlanner> task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(MotionPlannerTask<TrajOptMotionPlanner>::INOUT_PROGRAM_PORT),
              "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(MotionPlannerTask<TrajOptMotionPlanner>::INPUT_ENVIRONMENT_PORT),
              "environment");
    EXPECT_EQ(task.getInputPortMappings().single(MotionPlannerTask<TrajOptMotionPlanner>::INPUT_PROFILES_PORT),
              "profiles");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(MotionPlannerTask<TrajOptMotionPlanner>::INOUT_PROGRAM_PORT),
              "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(std::make_unique<MotionPlannerTask<TrajOptMotionPlanner>>("abc", config["config"], factory));
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(std::make_unique<MotionPlannerTask<TrajOptMotionPlanner>>("abc", config["config"], factory));
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(std::make_unique<MotionPlannerTask<TrajOptMotionPlanner>>("abc", config["config"], factory));
  }

  {  // Test run method
    auto data = std::make_unique<TaskComposerDataStorage>();
    {
      auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
      auto data2 = std::make_unique<TaskComposerDataStorage>();
      data2->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
      data2->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
      data2->setData("profiles", profiles);
      auto context = std::make_shared<TaskComposerContext>("abc", std::move(data2));
      MinLengthTask task("abc", "input_data", "environment", "profiles", "output_data", true);
      EXPECT_EQ(task.run(*context), 1);
      data->setData("input_data", context->data_storage->getData("output_data"));
      EXPECT_GE(context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 10);
    }
    TaskComposerLog log("TaskComposerMotionPlannerNodeInfoTests");
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    log.initial_data = *data;

    log.context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    MotionPlannerTask<TrajOptMotionPlanner> task(
        "abc", "input_data", "environment", "profiles", "output_data", false, true);
    EXPECT_EQ(task.run(*log.context), 1);
    log.dotgraph = task.getDotgraph(log.context->task_infos->getInfoMap());
    auto node_info = log.context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->return_value, 1);
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(log.context->isAborted(), false);
    EXPECT_EQ(log.context->isSuccessful(), true);
    EXPECT_GE(log.context->data_storage->getData("output_data").as<CompositeInstruction>().size(), 10);
    EXPECT_TRUE(log.context->task_infos->getAbortingNode().is_nil());

    tesseract::common::testSerialization<TaskComposerNodeInfo>(*node_info, "TaskComposerMotionPlannerNodeInfoTests");
    {
      const std::string filepath = tesseract::common::getTempPath() + "TaskComposerMotionPlannerLogTests.xml";
      tesseract::common::Serialization::toArchiveFileXML<TaskComposerLog>(log, filepath);
      auto ninput = tesseract::common::Serialization::fromArchiveFileXML<TaskComposerLog>(filepath);
      EXPECT_TRUE(ninput.initial_data.hasKey("environment"));
    }
  }

  {  // Failure missing input data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    MotionPlannerTask<TrajOptMotionPlanner> task(
        "abc", "input_data", "environment", "profiles", "output_data", false, true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing environment data
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("profiles", profiles);
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    MotionPlannerTask<TrajOptMotionPlanner> task(
        "abc", "input_data", "environment", "profiles", "output_data", false, true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(false));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    MotionPlannerTask<TrajOptMotionPlanner> task(
        "abc", "input_data", "environment", "profiles", "output_data", false, true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerRasterMotionTaskTests)  // NOLINT
{
  tesseract::common::GeneralResourceLocator locator;
  std::filesystem::path config_path(
      locator_->locateResource("package://tesseract_planning/task_composer/config/task_composer_plugins.yaml")
          ->getFilePath());
  TaskComposerPluginFactory factory(config_path, locator);

  {  // Construction
    RasterMotionTask task;
    EXPECT_EQ(task.getName(), "RasterMotionTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    RasterMotionTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(RasterMotionTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(RasterMotionTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(RasterMotionTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                           raster:
                             task: CartesianPipeline
                           transition:
                             task: CartesianPipeline)";
    YAML::Node config = YAML::Load(str);
    RasterMotionTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(RasterMotionTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(RasterMotionTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(RasterMotionTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0
                           raster:
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0
                           raster:
                             task: CartesianPipeline)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(TaskComposerTaskFactory<RasterMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    // Create raster task
    TaskComposerNode::UPtr task = factory.createTaskComposerNode("RasterFtPipeline");
    const std::string output_key = { "output_data" };

    // Define profiles
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();

    // Create Data Storage
    auto data_storage = std::make_unique<TaskComposerDataStorage>();
    data_storage->setData("planning_input", test_suite::rasterExampleProgram());
    data_storage->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data_storage->setData("profiles", profiles);

    // Solve raster plan
    auto executor = factory.createTaskComposerExecutor("TaskflowExecutor");
    auto context = std::make_shared<TaskComposerContext>(task->getName(), std::move(data_storage), true);
    TaskComposerFuture::UPtr future = executor->run(*task, std::move(context));
    future->wait();

    std::ofstream os1;
    os1.open(tesseract::common::getTempPath() + "TaskComposerRasterMotionTaskTests.dot");
    EXPECT_NO_THROW(task->dump(os1, nullptr, future->context->task_infos->getInfoMap()));  // NOLINT
    os1.close();

    EXPECT_EQ(future->context->isAborted(), false);
    EXPECT_EQ(future->context->isSuccessful(), true);
    EXPECT_TRUE(future->context->data_storage->hasKey(output_key));
    EXPECT_TRUE(future->context->task_infos->getAbortingNode().is_nil());
    auto info_map = future->context->task_infos->getInfoMap();
    EXPECT_EQ(info_map.size(), 77);
  }

  {  // Failure missing input data
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    RasterMotionTask task("abc", config["config"], factory);

    // Create Data Storage
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);

    // Solve
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure null input data
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    RasterMotionTask task("abc", config["config"], factory);

    // Create data storage
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", tesseract::common::AnyPoly());
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);

    // Solve
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure input data is not composite
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    RasterMotionTask task("abc", config["config"], factory);

    // Create data storage
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", tesseract::common::AnyPoly(tesseract::common::JointState()));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);

    // Solve
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, 0);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure input data is not composite
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           freespace:
                             task: FreespacePipeline
                             config:
                               abort_terminal: 0
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    RasterMotionTask task("abc", config["config"], factory);

    // Create data storage
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);

    // Solve
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, 0);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerRasterOnlyMotionTaskTests)  // NOLINT
{
  tesseract::common::GeneralResourceLocator locator;
  std::filesystem::path config_path(
      locator_->locateResource("package://tesseract_planning/task_composer/config/task_composer_plugins.yaml")
          ->getFilePath());
  TaskComposerPluginFactory factory(config_path, locator);

  {  // Construction
    RasterOnlyMotionTask task;
    EXPECT_EQ(task.getName(), "RasterOnlyMotionTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    RasterOnlyMotionTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(RasterOnlyMotionTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(RasterOnlyMotionTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(RasterOnlyMotionTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             task: CartesianPipeline
                           transition:
                             task: CartesianPipeline)";
    YAML::Node config = YAML::Load(str);
    RasterOnlyMotionTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 3);
    EXPECT_EQ(task.getInputPortMappings().single(RasterOnlyMotionTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(RasterOnlyMotionTask::INPUT_ENVIRONMENT_PORT), "environment");
    EXPECT_EQ(task.getOutputPortMappings().size(), 1);
    EXPECT_EQ(task.getOutputPortMappings().single(RasterOnlyMotionTask::INOUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutboundEdges().size(), 0);
    EXPECT_EQ(task.getInboundEdges().size(), 0);
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(
        TaskComposerTaskFactory<RasterOnlyMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(
        TaskComposerTaskFactory<RasterOnlyMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(
        TaskComposerTaskFactory<RasterOnlyMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(
        TaskComposerTaskFactory<RasterOnlyMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             task: CartesianPipeline)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(
        TaskComposerTaskFactory<RasterOnlyMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(
        TaskComposerTaskFactory<RasterOnlyMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(
        TaskComposerTaskFactory<RasterOnlyMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(
        TaskComposerTaskFactory<RasterOnlyMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Construction failure
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(
        TaskComposerTaskFactory<RasterOnlyMotionTask>{}.create("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method
    // Create raster task
    TaskComposerNode::UPtr task = factory.createTaskComposerNode("RasterFtOnlyPipeline");
    const std::string output_key{ "output_data" };

    // Define profiles
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();

    // Create Data Storage
    auto data_storage = std::make_unique<TaskComposerDataStorage>();
    data_storage->setData("planning_input", test_suite::rasterOnlyExampleProgram());
    data_storage->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data_storage->setData("profiles", profiles);

    // Solve raster plan
    auto executor = factory.createTaskComposerExecutor("TaskflowExecutor");
    auto context = std::make_shared<TaskComposerContext>(task->getName(), std::move(data_storage), true);
    TaskComposerFuture::UPtr future = executor->run(*task, std::move(context));
    future->wait();

    std::ofstream os1;
    os1.open(tesseract::common::getTempPath() + "TaskComposerRasterOnlyMotionTaskTests.dot");
    EXPECT_NO_THROW(task->dump(os1, nullptr, future->context->task_infos->getInfoMap()));  // NOLINT
    os1.close();

    EXPECT_EQ(future->context->isAborted(), false);
    EXPECT_EQ(future->context->isSuccessful(), true);
    EXPECT_TRUE(future->context->data_storage->hasKey(output_key));
    EXPECT_TRUE(future->context->task_infos->getAbortingNode().is_nil());
    auto info_map = future->context->task_infos->getInfoMap();
    EXPECT_EQ(info_map.size(), 61);
  }

  {  // Failure missing input data
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    RasterOnlyMotionTask task("abc", config["config"], factory);

    // Create Data Storage
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);

    // Solve
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure null input data
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    RasterOnlyMotionTask task("abc", config["config"], factory);

    // Create data storage
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", tesseract::common::AnyPoly());
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);

    // Solve
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, -1);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), true);
    EXPECT_EQ(context->isSuccessful(), false);
    EXPECT_FALSE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure input data is not composite
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    RasterOnlyMotionTask task("abc", config["config"], factory);

    // Create data storage
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", tesseract::common::AnyPoly(tesseract::common::JointState()));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);

    // Solve
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, 0);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }

  {  // Failure input data is not composite
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             environment: environment
                             profiles: profiles
                           outputs:
                             program: output_data
                           raster:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0
                           transition:
                             task: CartesianPipeline
                             config:
                               abort_terminal: 0)";
    YAML::Node config = YAML::Load(str);
    RasterOnlyMotionTask task("abc", config["config"], factory);

    // Create data storage
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", test_suite::jointInterpolateExampleProgramABB(true));
    data->setData("environment", std::shared_ptr<const tesseract::environment::Environment>(env_));
    data->setData("profiles", profiles);

    // Solve
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");

    EXPECT_TRUE(node_info.has_value());
    EXPECT_EQ(node_info->color, "red");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_EQ(node_info->status_code, 0);
    EXPECT_EQ(node_info->status_message.empty(), false);
    EXPECT_EQ(node_info->aborted, false);
    EXPECT_EQ(context->isAborted(), false);
    EXPECT_EQ(context->isSuccessful(), true);
    EXPECT_TRUE(context->task_infos->getAbortingNode().is_nil());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerContactCheckProfileTest)  // NOLINT
{
  {  // Constructor
    ContactCheckProfile profile;

    EXPECT_EQ(profile.contact_manager_config.default_margin, 0);
    EXPECT_EQ(profile.collision_check_config.type, tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE);
    EXPECT_NEAR(profile.collision_check_config.longest_valid_segment_length, 0.05, 1e-6);
    EXPECT_EQ(profile.collision_check_config.exit_condition, tesseract::collision::CollisionCheckExitType::FIRST);
    EXPECT_EQ(profile.margin_relaxation, 0);
  }

  {  // Margin relaxation and exit condition from yaml
    const std::string yaml_string = R"(config:
                                         collision_check_config:
                                           type: LVS_CONTINUOUS
                                         margin_relaxation: 0.005)";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    ContactCheckProfile profile(config["config"], plugin_factory);

    EXPECT_EQ(profile.collision_check_config.type, tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS);
    EXPECT_EQ(profile.collision_check_config.exit_condition, tesseract::collision::CollisionCheckExitType::FIRST);
    EXPECT_NEAR(profile.margin_relaxation, 0.005, 1e-12);
    EXPECT_NE(profile, ContactCheckProfile());

    tesseract::common::testSerialization<ContactCheckProfile>(profile, "TaskComposerContactCheckProfileTest");
  }

  {  // The exit condition from yaml
    const std::string yaml_string = R"(config:
                                         collision_check_config:
                                           exit_condition: ONE_PER_STEP)";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    ContactCheckProfile profile(config["config"], plugin_factory);
    EXPECT_EQ(profile.collision_check_config.exit_condition,
              tesseract::collision::CollisionCheckExitType::ONE_PER_STEP);
  }

  {  // A negative margin relaxation is rejected
    const std::string yaml_string = R"(config:
                                         margin_relaxation: -0.005)";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    EXPECT_ANY_THROW(ContactCheckProfile(config["config"], plugin_factory));  // NOLINT
  }

  {  // Constructor
    const std::string yaml_string = R"(config:
                                         contact_manager_config:
                                           default_margin: 0
                                         collision_check_config:
                                           type: LVS_DISCRETE
                                           longest_valid_segment_length: 0.05)";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    ContactCheckProfile profile(config["config"], plugin_factory);

    EXPECT_EQ(profile.contact_manager_config.default_margin, 0);
    EXPECT_EQ(profile.collision_check_config.type, tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE);
    EXPECT_NEAR(profile.collision_check_config.longest_valid_segment_length, 0.05, 1e-6);
  }
  {  // Constructor
    const std::string yaml_string = R"(config:
                                      )";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    ContactCheckProfile profile(config["config"], plugin_factory);

    EXPECT_EQ(profile.contact_manager_config.default_margin, 0);
    EXPECT_EQ(profile.collision_check_config.type, tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE);
    EXPECT_NEAR(profile.collision_check_config.longest_valid_segment_length, 0.05, 1e-6);
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerContactCheckTaskMarginRelaxationTests)  // NOLINT
{
  using tesseract::collision::CollisionEvaluatorType;

  {  // Discrete: no relaxation fails at margin 1.5, a relaxation of 1.5 validates at margin 0 and passes
    auto [result, info] =
        runContactCheckTask<DiscreteContactCheckTask>(env_, CollisionEvaluatorType::LVS_DISCRETE, 1.5, 0);
    EXPECT_EQ(result, 0);
    // The default exit condition FIRST reports the first invalid step only
    EXPECT_EQ(info.data_storage.getData("invalid_indices").as<std::vector<std::size_t>>().size(), 1);

    std::tie(result, info) =
        runContactCheckTask<DiscreteContactCheckTask>(env_, CollisionEvaluatorType::LVS_DISCRETE, 1.5, 1.5);
    EXPECT_EQ(result, 1);
    EXPECT_EQ(info.color, "green");
    EXPECT_FALSE(info.data_storage.hasKey("invalid_indices"));

    std::tie(result, info) =
        runContactCheckTask<DiscreteContactCheckTask>(env_, CollisionEvaluatorType::LVS_DISCRETE, 1.5, -0.1);
    EXPECT_EQ(result, 0);
    EXPECT_NE(info.status_message.find("margin_relaxation"), std::string::npos);
  }

  {  // Continuous
    auto [result, info] =
        runContactCheckTask<ContinuousContactCheckTask>(env_, CollisionEvaluatorType::LVS_CONTINUOUS, 1.5, 0);
    EXPECT_EQ(result, 0);
    EXPECT_FALSE(info.data_storage.getData("invalid_indices").as<std::vector<std::size_t>>().empty());

    std::tie(result, info) =
        runContactCheckTask<ContinuousContactCheckTask>(env_, CollisionEvaluatorType::LVS_CONTINUOUS, 1.5, 1.5);
    EXPECT_EQ(result, 1);
    EXPECT_EQ(info.color, "green");
    EXPECT_FALSE(info.data_storage.hasKey("invalid_indices"));

    std::tie(result, info) =
        runContactCheckTask<ContinuousContactCheckTask>(env_, CollisionEvaluatorType::LVS_CONTINUOUS, 1.5, -0.1);
    EXPECT_EQ(result, 0);
    EXPECT_NE(info.status_message.find("margin_relaxation"), std::string::npos);
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerFixStateBoundsProfileTest)  // NOLINT
{
  {  // Constructor

    FixStateBoundsProfile profile;

    EXPECT_EQ(profile.mode, FixStateBoundsProfile::Settings::ALL);
    EXPECT_EQ(profile.max_deviation_global, std::numeric_limits<double>::max());
    EXPECT_EQ(profile.upper_bounds_reduction, std::numeric_limits<float>::epsilon());
    EXPECT_EQ(profile.lower_bounds_reduction, std::numeric_limits<float>::epsilon());
  }
  {  // Constructor
    const std::string yaml_string = R"(config:
                                      mode: START_ONLY
                                      max_deviation_global: 1000.0
                                      upper_bounds_reduction: 1000.0
                                      lower_bounds_reduction: 100.0)";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    FixStateBoundsProfile profile(config["config"], plugin_factory);

    EXPECT_EQ(profile.mode, FixStateBoundsProfile::Settings::START_ONLY);
    EXPECT_NEAR(profile.max_deviation_global, 1000.0, 1e-6);
    EXPECT_NEAR(profile.upper_bounds_reduction, 1000.0, 1e-6);
    EXPECT_NEAR(profile.lower_bounds_reduction, 100.0, 1e-6);
  }
  {  // Constructor
    const std::string yaml_string = R"(config:
                                      )";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    FixStateBoundsProfile profile(config["config"], plugin_factory);

    EXPECT_EQ(profile.mode, FixStateBoundsProfile::Settings::ALL);
    EXPECT_EQ(profile.max_deviation_global, std::numeric_limits<double>::max());
    EXPECT_EQ(profile.upper_bounds_reduction, std::numeric_limits<float>::epsilon());
    EXPECT_EQ(profile.lower_bounds_reduction, std::numeric_limits<float>::epsilon());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerFixStateCollisionProfileTest)  // NOLINT
{
  {  // Constructor

    FixStateCollisionProfile profile;

    EXPECT_EQ(profile.mode, FixStateCollisionProfile::Settings::ALL);
    std::vector<FixStateCollisionProfile::CorrectionMethod> workflow{
      FixStateCollisionProfile::CorrectionMethod::TRAJOPT, FixStateCollisionProfile::CorrectionMethod::RANDOM_SAMPLER
    };
    EXPECT_EQ(profile.correction_workflow, workflow);
    EXPECT_NEAR(profile.jiggle_factor, 0.02, 1e-6);
    EXPECT_EQ(profile.sampling_attempts, 100);
  }
  {  // Constructor
    const std::string yaml_string = R"(config:
                                         mode: ALL
                                         correction_workflow:
                                           - TRAJOPT
                                           - RANDOM_SAMPLER
                                         jiggle_factor: 0.02
                                         contact_manager_config:
                                           default_margin: 0
                                         collision_check_config:
                                           type: LVS_DISCRETE
                                           longest_valid_segment_length: 0.05
                                         sampling_attempts: 100)";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    FixStateCollisionProfile profile(config["config"], plugin_factory);

    EXPECT_EQ(profile.mode, FixStateCollisionProfile::Settings::ALL);
    std::vector<FixStateCollisionProfile::CorrectionMethod> workflow{
      FixStateCollisionProfile::CorrectionMethod::TRAJOPT, FixStateCollisionProfile::CorrectionMethod::RANDOM_SAMPLER
    };
    EXPECT_EQ(profile.correction_workflow, workflow);
    EXPECT_NEAR(profile.jiggle_factor, 0.02, 1e-6);
    EXPECT_EQ(profile.contact_manager_config.default_margin, 0);
    EXPECT_EQ(profile.collision_check_config.type, tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE);
    EXPECT_NEAR(profile.collision_check_config.longest_valid_segment_length, 0.05, 1e-6);
    EXPECT_EQ(profile.sampling_attempts, 100);
  }

  {  // Constructor
    const std::string yaml_string = R"(config:
                                      )";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    FixStateCollisionProfile profile(config["config"], plugin_factory);

    EXPECT_EQ(profile.mode, FixStateCollisionProfile::Settings::ALL);
    std::vector<FixStateCollisionProfile::CorrectionMethod> workflow{
      FixStateCollisionProfile::CorrectionMethod::TRAJOPT, FixStateCollisionProfile::CorrectionMethod::RANDOM_SAMPLER
    };
    EXPECT_EQ(profile.correction_workflow, workflow);
    EXPECT_NEAR(profile.jiggle_factor, 0.02, 1e-6);
    EXPECT_EQ(profile.collision_check_config.type, tesseract::collision::CollisionEvaluatorType::DISCRETE);
    EXPECT_NEAR(profile.collision_check_config.longest_valid_segment_length, 0.005, 1e-6);
    EXPECT_EQ(profile.sampling_attempts, 100);
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerKinematicLimitsCheckProfileTest)  // NOLINT
{
  {  // Constructor

    KinematicLimitsCheckProfile profile;

    EXPECT_EQ(profile.check_position, true);
    EXPECT_EQ(profile.check_velocity, true);
    EXPECT_EQ(profile.check_acceleration, true);
  }
  {  // Constructor
    const std::string yaml_string = R"(config:
                                        check_position: false
                                        check_velocity: false
                                        check_acceleration: true)";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    KinematicLimitsCheckProfile profile(config["config"], plugin_factory);

    EXPECT_EQ(profile.check_position, false);
    EXPECT_EQ(profile.check_velocity, false);
    EXPECT_EQ(profile.check_acceleration, true);
  }

  {  // Constructor
    const std::string yaml_string = R"(config:
                                        check_position: false
                                        check_velocity: false
                                      )";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    KinematicLimitsCheckProfile profile(config["config"], plugin_factory);

    EXPECT_EQ(profile.check_position, false);
    EXPECT_EQ(profile.check_velocity, false);
    EXPECT_EQ(profile.check_acceleration, true);
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerMinLengthProfileTest)  // NOLINT
{
  {  // Constructor

    MinLengthProfile profile;

    EXPECT_EQ(profile.min_length, 10);
  }

  {  // Constructor
    const std::string yaml_string = R"(
config:
  min_length: 5)";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    MinLengthProfile profile(config["config"], plugin_factory);

    EXPECT_EQ(profile.min_length, 5);
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerProfileSwitchProfileTest)  // NOLINT
{
  {  // Constructor

    ProfileSwitchProfile profile;

    EXPECT_EQ(profile.return_value, 1);
  }
  {  // Constructor
    const std::string yaml_string = R"(
config:
  return_value: 5)";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    ProfileSwitchProfile profile(config["config"], plugin_factory);

    EXPECT_EQ(profile.return_value, 5);
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerUpsampleTrajectoryProfileTest)  // NOLINT
{
  {  // Constructor

    UpsampleTrajectoryProfile profile;

    EXPECT_NEAR(profile.longest_valid_segment_length, 0.1, 1e-6);
  }
  {  // Constructor
    const std::string yaml_string = R"(config:
                                        longest_valid_segment_length: 0.5)";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    UpsampleTrajectoryProfile profile(config["config"], plugin_factory);

    EXPECT_NEAR(profile.longest_valid_segment_length, 0.5, 1e-6);
  }
}

/** @brief The blend radius at the corner of blendCornerProgram, joint-space distance */
const double BLEND_RADIUS{ 0.3 };

/** @brief A planned program of state waypoints through a sharp, right-angled corner: the base turns, then the shoulder
 * tilts */
CompositeInstruction blendCornerProgram()
{
  const std::vector<tesseract::common::JointId> joint_ids{ "joint_1", "joint_2", "joint_3",
                                                           "joint_4", "joint_5", "joint_6" };
  Eigen::MatrixXd p(6, 3);
  p.col(0) << -0.6, 0.1, 0.1, 0, 0.6, 0;
  p.col(1) << 0.2, 0.1, 0.1, 0, 0.6, 0;
  p.col(2) << 0.2, 0.7, 0.1, 0, 0.6, 0;

  CompositeInstruction program(DEFAULT_PROFILE_KEY,
                               tesseract::common::ManipulatorInfo("manipulator", "base_link", "tool0"));
  for (Eigen::Index i = 0; i < p.cols(); ++i)
    program.push_back(MoveInstruction(StateWaypoint(joint_ids, p.col(i)), MoveInstructionType::FREESPACE));
  return program;
}

/** @brief Profiles blending at BLEND_RADIUS in the namespace of the BlendPathTask */
std::shared_ptr<tesseract::common::ProfileDictionary> blendProfiles()
{
  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  auto profile = std::make_shared<BlendPathProfile>();
  profile->radius = BLEND_RADIUS;
  profiles->addProfile("BlendPathTask", DEFAULT_PROFILE_KEY, profile);
  return profiles;
}

/** @brief A ReduceBlendTask in the namespace of the BlendPathTask, with all of its ports mapped */
std::unique_ptr<ReduceBlendTask> makeReduceBlendTask(int rung)
{
  TaskComposerPluginFactory factory;
  const std::string str = "conditional: true\n"
                          "namespace: BlendPathTask\n"
                          "rung: " +
                          std::to_string(rung) +
                          "\n"
                          "inputs:\n"
                          "  program: input_data\n"
                          "  blended_program: blended_data\n"
                          "  profiles: profiles\n"
                          "  ladder: blend_ladder\n"
                          "  invalid_indices: invalid_indices\n"
                          "outputs:\n"
                          "  program: output_data\n"
                          "  ladder: blend_ladder\n"
                          "  rest_indices: rest_indices\n";
  return std::make_unique<ReduceBlendTask>("ReduceBlendTask", YAML::Load(str), factory);
}

/** @brief The data of a ReduceBlendTask after rung 0: the planned and blended corner and the ladder state */
std::unique_ptr<TaskComposerDataStorage> reduceBlendData()
{
  const CompositeInstruction program = blendCornerProgram();
  auto profiles = blendProfiles();
  const Eigen::VectorXd radii = getBlendRadii(program, *profiles, "BlendPathTask");

  auto data = std::make_unique<TaskComposerDataStorage>();
  data->setData("input_data", program);
  data->setData("blended_data", blendCorners(program, radii));
  data->setData("profiles", profiles);
  data->setData("blend_ladder", initBlendLadder(getJointPolyline(program), radii));
  return data;
}

/** @brief The sample of the corner of a program from blendCornerProgram in its blended program */
std::size_t cornerSample(const CompositeInstruction& program, const CompositeInstruction& blended)
{
  return getBlendedWaypointIndices(program, blended).at(1);
}

/** @brief Expect two programs to hold the same joint positions, sample by sample */
void expectSameSamples(const CompositeInstruction& actual, const CompositeInstruction& expected)
{
  const Eigen::MatrixXd a = getJointPolyline(actual);
  const Eigen::MatrixXd e = getJointPolyline(expected);
  ASSERT_EQ(a.cols(), e.cols());
  EXPECT_TRUE(a.isApprox(e, 1e-12));
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerBlendPathTaskTests)  // NOLINT
{
  {  // Construction
    BlendPathTask task;
    EXPECT_EQ(task.getName(), "BlendPathTask");
    EXPECT_EQ(task.isConditional(), true);
  }

  {  // Construction
    BlendPathTask task("abc", "input_data", "profiles", "output_data", false);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), false);
    EXPECT_EQ(task.getInputPortMappings().single(BlendPathTask::INOUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(BlendPathTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getOutputPortMappings().single(BlendPathTask::INOUT_PROGRAM_PORT), "output_data");
  }

  {  // Construction
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           inputs:
                             program: input_data
                             profiles: profiles
                           outputs:
                             program: output_data
                             ladder: blend_ladder)";
    YAML::Node config = YAML::Load(str);
    BlendPathTask task("abc", config["config"], factory);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getInputPortMappings().size(), 2);
    EXPECT_EQ(task.getOutputPortMappings().size(), 2);
    EXPECT_EQ(task.getOutputPortMappings().single(BlendPathTask::OUTPUT_LADDER_PORT), "blend_ladder");
    EXPECT_TRUE(BlendPathTask::schema().applyConfig(config["config"]).empty());
  }

  {  // Construction failure
    TaskComposerPluginFactory factory;
    std::string str = R"(config:
                           conditional: true
                           outputs:
                             program: output_data)";
    YAML::Node config = YAML::Load(str);
    EXPECT_ANY_THROW(std::make_unique<BlendPathTask>("abc", config["config"], factory));  // NOLINT
  }

  {  // Test run method: the corner is blended as blendCorners does and the ladder starts at rung 0
    TaskComposerPluginFactory factory;
    YAML::Node config = YAML::Load("inputs: {program: input_data, profiles: profiles}\n"
                                   "outputs: {program: output_data, ladder: blend_ladder}");
    BlendPathTask task("BlendPathTask", config, factory);

    const CompositeInstruction program = blendCornerProgram();
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", program);
    data->setData("profiles", blendProfiles());
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task.run(*context), 1);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");
    EXPECT_EQ(node_info->color, "green");
    EXPECT_EQ(node_info->status_code, 1);
    EXPECT_FALSE(node_info->status_message.empty());
    EXPECT_TRUE(context->isSuccessful());

    const Eigen::Vector3d radii(BLEND_RADIUS, BLEND_RADIUS, BLEND_RADIUS);
    const auto output = context->data_storage->getData("output_data").as<CompositeInstruction>();
    expectSameSamples(output, blendCorners(program, radii));
    EXPECT_GT(output.getMoveInstructionCount(), program.getMoveInstructionCount());

    const auto ladder = context->data_storage->getData("blend_ladder").as<BlendLadderState>();
    EXPECT_EQ(ladder, initBlendLadder(getJointPolyline(program), radii));
    EXPECT_EQ(ladder.rung, BlendRung::AS_PLANNED);
    EXPECT_NEAR(ladder.planned_radii(1), BLEND_RADIUS, 1e-12);
  }

  {  // Failure: the input is not a composite instruction
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", std::vector<std::size_t>{ 1 });
    data->setData("profiles", blendProfiles());
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    BlendPathTask task("BlendPathTask", "input_data", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_NE(node_info->status_message.find("composite instruction"), std::string::npos);
  }

  {  // Failure: a cartesian waypoint cannot be blended in joint space
    CompositeInstruction program(DEFAULT_PROFILE_KEY,
                                 tesseract::common::ManipulatorInfo("manipulator", "base_link", "tool0"));
    for (int i = 0; i < 3; ++i)
      program.push_back(MoveInstruction(CartesianWaypoint(Eigen::Isometry3d::Identity()), MoveInstructionType::LINEAR));

    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", program);
    data->setData("profiles", blendProfiles());
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    BlendPathTask task("BlendPathTask", "input_data", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    auto node_info = context->task_infos->getInfo(task.getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");
    EXPECT_EQ(node_info->return_value, 0);
    EXPECT_NE(node_info->status_message.find("BlendPathTask: "), std::string::npos);
  }

  {  // Failure missing profiles data
    auto data = std::make_unique<TaskComposerDataStorage>();
    data->setData("input_data", blendCornerProgram());
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    BlendPathTask task("BlendPathTask", "input_data", "profiles", "output_data", true);
    EXPECT_EQ(task.run(*context), 0);
    EXPECT_TRUE(context->isAborted());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerReduceBlendTaskTests)  // NOLINT
{
  {  // Construction
    ReduceBlendTask task;
    EXPECT_EQ(task.getName(), "ReduceBlendTask");
    EXPECT_EQ(task.isConditional(), true);
    EXPECT_EQ(task.getRung(), BlendRung::LOCAL_REDUCE);
  }

  {  // Construction
    ReduceBlendTask task("abc",
                         BlendRung::PER_EDGE_GLOBAL,
                         "input_data",
                         "blended_data",
                         "profiles",
                         "blend_ladder",
                         "output_data",
                         false);
    EXPECT_EQ(task.getName(), "abc");
    EXPECT_EQ(task.isConditional(), false);
    EXPECT_EQ(task.getRung(), BlendRung::PER_EDGE_GLOBAL);
    EXPECT_EQ(task.getInputPortMappings().single(ReduceBlendTask::INPUT_PROGRAM_PORT), "input_data");
    EXPECT_EQ(task.getInputPortMappings().single(ReduceBlendTask::INPUT_BLENDED_PROGRAM_PORT), "blended_data");
    EXPECT_EQ(task.getInputPortMappings().single(ReduceBlendTask::INPUT_PROFILES_PORT), "profiles");
    EXPECT_EQ(task.getInputPortMappings().single(ReduceBlendTask::INOUT_LADDER_PORT), "blend_ladder");
    EXPECT_EQ(task.getOutputPortMappings().single(ReduceBlendTask::OUTPUT_PROGRAM_PORT), "output_data");
    EXPECT_EQ(task.getOutputPortMappings().single(ReduceBlendTask::INOUT_LADDER_PORT), "blend_ladder");
  }

  {  // Construction from yaml, every rung
    for (int rung = 1; rung <= 5; ++rung)
      EXPECT_EQ(makeReduceBlendTask(rung)->getRung(), static_cast<BlendRung>(rung));
  }

  {  // Construction failure: the rung is missing or out of range
    TaskComposerPluginFactory factory;
    YAML::Node config = YAML::Load("inputs: {program: input_data, blended_program: blended_data, profiles: profiles, "
                                   "ladder: blend_ladder}\n"
                                   "outputs: {program: output_data, ladder: blend_ladder}");
    EXPECT_ANY_THROW(std::make_unique<ReduceBlendTask>("abc", config, factory));  // NOLINT
    EXPECT_FALSE(ReduceBlendTask::schema().applyConfig(config).empty());
    EXPECT_ANY_THROW(makeReduceBlendTask(0));  // NOLINT
    EXPECT_ANY_THROW(makeReduceBlendTask(6));  // NOLINT
  }

  {  // Rungs 1 to 5, the previous rung invalid at the corner, which marks both edges as offending
    for (int r = 1; r <= 5; ++r)
    {
      const auto rung = static_cast<BlendRung>(r);
      auto task = makeReduceBlendTask(r);
      auto data = reduceBlendData();
      const auto planned = data->getData("blend_ladder").as<BlendLadderState>().planned_radii;
      const auto program = data->getData("input_data").as<CompositeInstruction>();
      const auto blended = data->getData("blended_data").as<CompositeInstruction>();
      data->setData("invalid_indices", std::vector<std::size_t>{ cornerSample(program, blended) });
      auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
      EXPECT_EQ(task->run(*context), 1);
      auto node_info = context->task_infos->getInfo(task->getUUID());
      if (!node_info.has_value())
        throw std::runtime_error("failed");
      EXPECT_EQ(node_info->color, "green");
      EXPECT_NE(node_info->status_message.find("2 of 2 edges offending"), std::string::npos);

      const auto ladder = context->data_storage->getData("blend_ladder").as<BlendLadderState>();
      EXPECT_EQ(ladder.rung, rung);
      EXPECT_EQ(ladder.offending_edges, std::vector<bool>({ true, true }));
      EXPECT_EQ(node_info->data_storage.getData("ladder").as<BlendLadderState>(), ladder);

      const auto output = context->data_storage->getData("output_data").as<CompositeInstruction>();
      const auto rest = context->data_storage->getData("rest_indices").as<std::vector<std::size_t>>();

      // Every waypoint touches an offending edge; a zero radius, a stop as planned, stays zero
      const BlendLadderOptions options;
      const Eigen::VectorXd minimum =
          planned.unaryExpr([&](double radius) { return std::min(radius, options.minimum_radius); });
      const Eigen::VectorXd reduced = planned.unaryExpr([&](double radius) {
        return std::max(radius * options.reduction_factor, std::min(radius, options.minimum_radius));
      });
      const CornerBlendOptions blend_options = BlendPathProfile().blend_options;
      switch (rung)
      {
        case BlendRung::LOCAL_REDUCE:
          EXPECT_NEAR(ladder.local_radii(1), options.reduction_factor * planned(1), 1e-12);
          expectSameSamples(output, blendCorners(program, reduced, blend_options));
          EXPECT_TRUE(rest.empty());
          break;
        case BlendRung::LOCAL_MINIMUM:
          EXPECT_NEAR(ladder.local_radii(1), options.minimum_radius, 1e-12);
          expectSameSamples(output, blendCorners(program, minimum, blend_options));
          EXPECT_TRUE(rest.empty());
          break;
        case BlendRung::GLOBAL_MINIMUM:
          EXPECT_NEAR(ladder.local_radii(1), planned(1), 1e-12);
          expectSameSamples(output, blendCorners(program, minimum, blend_options));
          EXPECT_TRUE(rest.empty());
          break;
        case BlendRung::PER_EDGE_LOCAL:
        case BlendRung::PER_EDGE_GLOBAL:
          EXPECT_EQ(rest, std::vector<std::size_t>{ cornerSample(program, output) });
          break;
        case BlendRung::AS_PLANNED:
          ADD_FAILURE() << "rung 0 is not a ReduceBlendTask rung";
          break;
      }
    }
  }

  {  // Rung 1 without invalid indices: no edge is known to offend, so every waypoint is reduced
    auto task = makeReduceBlendTask(1);
    auto data = reduceBlendData();
    const auto planned = data->getData("blend_ladder").as<BlendLadderState>().planned_radii;
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task->run(*context), 1);
    const auto ladder = context->data_storage->getData("blend_ladder").as<BlendLadderState>();
    EXPECT_EQ(ladder.offending_edges, std::vector<bool>({ false, false }));
    EXPECT_NEAR(ladder.local_radii(1), BlendLadderOptions().reduction_factor * planned(1), 1e-12);
  }

  {  // Failure: the program is not a composite instruction
    auto task = makeReduceBlendTask(1);
    auto data = reduceBlendData();
    data->setData("input_data", std::vector<std::size_t>{ 1 });
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task->run(*context), 0);
    auto node_info = context->task_infos->getInfo(task->getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");
    EXPECT_NE(node_info->status_message.find("composite instructions"), std::string::npos);
  }

  {  // Failure: the ladder state is of the wrong type
    auto task = makeReduceBlendTask(1);
    auto data = reduceBlendData();
    data->setData("blend_ladder", blendCornerProgram());
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task->run(*context), 0);
    auto node_info = context->task_infos->getInfo(task->getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");
    EXPECT_NE(node_info->status_message.find("ladder state"), std::string::npos);
  }

  {  // Failure: the invalid indices are of the wrong type
    auto task = makeReduceBlendTask(1);
    auto data = reduceBlendData();
    data->setData("invalid_indices", blendCornerProgram());
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task->run(*context), 0);
    auto node_info = context->task_infos->getInfo(task->getUUID());
    if (!node_info.has_value())
      throw std::runtime_error("failed");
    EXPECT_NE(node_info->status_message.find("invalid indices"), std::string::npos);
  }

  {  // Failure missing ladder data
    auto task = makeReduceBlendTask(1);
    auto data = reduceBlendData();
    data->removeData("blend_ladder");
    auto context = std::make_shared<TaskComposerContext>("abc", std::move(data));
    EXPECT_EQ(task->run(*context), 0);
    EXPECT_TRUE(context->isAborted());
  }
}

TEST_F(TesseractTaskComposerPlanningUnit, TaskComposerBlendPathProfileTest)  // NOLINT
{
  {  // Constructor
    BlendPathProfile profile;
    EXPECT_NEAR(profile.radius, 0.1, 1e-12);
    EXPECT_EQ(profile, BlendPathProfile());
  }

  {  // Constructor
    const std::string yaml_string = R"(config:
                                         radius: 0.2
                                         max_step: 0.02
                                         min_samples: 10
                                         min_corner_spacing: 0.1
                                         reduction_factor: 0.25
                                         minimum_radius: 0.001)";

    YAML::Node config = YAML::Load(yaml_string);
    tesseract::common::ProfilePluginFactory plugin_factory;
    BlendPathProfile profile(config["config"], plugin_factory);

    EXPECT_NEAR(profile.radius, 0.2, 1e-12);
    EXPECT_NEAR(profile.blend_options.max_step, 0.02, 1e-12);
    EXPECT_EQ(profile.blend_options.min_samples, 10);
    EXPECT_NEAR(profile.blend_options.min_corner_spacing, 0.1, 1e-12);
    EXPECT_NEAR(profile.ladder_options.reduction_factor, 0.25, 1e-12);
    EXPECT_NEAR(profile.ladder_options.minimum_radius, 0.001, 1e-12);
    EXPECT_NE(profile, BlendPathProfile());

    tesseract::common::testSerialization<BlendPathProfile>(profile, "TaskComposerBlendPathProfileTest");
  }

  {  // Constructor failure: out of range or unparsable
    tesseract::common::ProfilePluginFactory plugin_factory;
    for (const char* yaml_string : { "radius: -1",
                                     "max_step: 0",
                                     "reduction_factor: 1",
                                     "reduction_factor: .nan",
                                     "minimum_radius: 0",
                                     "radius: [1, 2]" })
    {
      EXPECT_ANY_THROW(BlendPathProfile(YAML::Load(yaml_string), plugin_factory)) << yaml_string;  // NOLINT
    }
  }

  {  // The radius per move instruction, the default profile where none is set
    auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
    auto corner = std::make_shared<BlendPathProfile>();
    corner->radius = 0.2;
    profiles->addProfile("ns", "CORNER", corner);

    CompositeInstruction program = blendCornerProgram();
    program.at(1).as<MoveInstructionPoly>().setProfile("CORNER");
    const Eigen::VectorXd radii = getBlendRadii(program, *profiles, "ns");
    ASSERT_EQ(radii.size(), 3);
    EXPECT_NEAR(radii(0), BlendPathProfile().radius, 1e-12);
    EXPECT_NEAR(radii(1), 0.2, 1e-12);
    EXPECT_NEAR(radii(2), BlendPathProfile().radius, 1e-12);
    EXPECT_EQ(*getBlendCompositeProfile(program, *profiles, "ns"), BlendPathProfile());
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
