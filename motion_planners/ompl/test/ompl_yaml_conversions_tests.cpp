/**
 * @file ompl_yaml_conversions_tests.cpp
 * @brief This contains unit test for the tesseract ompl planner yaml conversions
 *
 * @author Samantha Smith
 * @date July 29, 2025
 *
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
#include <ompl/geometric/planners/sbl/SBL.h>
#include <ompl/geometric/planners/est/EST.h>
#include <ompl/geometric/planners/kpiece/LBKPIECE1.h>
#include <ompl/geometric/planners/kpiece/BKPIECE1.h>
#include <ompl/geometric/planners/kpiece/KPIECE1.h>
#include <ompl/geometric/planners/rrt/RRT.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ompl/geometric/planners/rrt/TRRT.h>
#include <ompl/geometric/planners/prm/PRM.h>
#include <ompl/geometric/planners/prm/PRMstar.h>
#include <ompl/geometric/planners/prm/LazyPRMstar.h>
#include <ompl/geometric/planners/prm/SPARS.h>

#include <ompl/util/RandomNumbers.h>

#include <cmath>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/types.h>
#include <tesseract/common/profile_dictionary.h>

#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/kinematic_group.h>

#include <tesseract/scene_graph/link.h>
#include <tesseract/scene_graph/joint.h>

#include <tesseract/environment/environment.h>
#include <tesseract/environment/utils.h>
#include <tesseract/environment/commands/add_link_command.h>

#include <tesseract/motion_planners/ompl/ompl_motion_planner.h>
#include <tesseract/motion_planners/ompl/ompl_planner_configurator.h>
#include <tesseract/motion_planners/ompl/yaml_extensions.h>
#include <tesseract/motion_planners/ompl/profile/ompl_real_vector_move_profile.h>

#include <tesseract/motion_planners/types.h>
#include <tesseract/motion_planners/utils.h>
#include <tesseract/motion_planners/simple/interpolation.h>

#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/utils.h>

using namespace tesseract::scene_graph;
using namespace tesseract::collision;
using namespace tesseract::environment;
using namespace tesseract::geometry;
using namespace tesseract::kinematics;
using namespace tesseract::motion_planners;
using namespace tesseract::command_language;

/** @brief Absolute tolerance for doubles read back from YAML; yaml-cpp writes doubles with full precision */
static const double YAML_TEST_TOLERANCE = 1e-6;

class OMPLYAMLTestFixture : public ::testing::Test
{
public:
  OMPLYAMLTestFixture() = default;
  using ::testing::Test::Test;
};

TEST(OMPLYAMLTestFixture, OMPLYAMLSBLConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    SBLConfigurator configurator;
    EXPECT_NEAR(configurator.range, 0, 1e-6);
  }

  const std::string yaml_string = R"(range: 1.0
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<SBLConfigurator>();
    EXPECT_NEAR(configurator.range, 1.0, 1e-6);
  }

  {  // encode
    SBLConfigurator configurator;
    configurator.range = 1.0;
    YAML::Node n(configurator);
    EXPECT_NEAR(n["range"].as<double>(), 1.0, 1e-6);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLESTConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    ESTConfigurator configurator;
    EXPECT_NEAR(configurator.range, 0, 1e-6);
    EXPECT_NEAR(configurator.goal_bias, 0.05, 1e-6);
  }

  const std::string yaml_string = R"(
                                    range: 1.0
                                    goal_bias: 0.04
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<ESTConfigurator>();
    EXPECT_NEAR(configurator.range, 1.0, 1e-6);
    EXPECT_NEAR(configurator.goal_bias, 0.04, 1e-6);
  }

  {  // encode
    ESTConfigurator configurator;
    configurator.range = 1.0;
    configurator.goal_bias = 0.04;
    YAML::Node n(configurator);
    EXPECT_NEAR(n["range"].as<double>(), 1.0, 1e-6);
    EXPECT_NEAR(n["goal_bias"].as<double>(), 0.04, 1e-6);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLLBKPIECE1ConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    LBKPIECE1Configurator configurator;
    EXPECT_NEAR(configurator.range, 0, 1e-6);
    EXPECT_NEAR(configurator.border_fraction, 0.9, 1e-6);
    EXPECT_NEAR(configurator.min_valid_path_fraction, 0.5, 1e-6);
  }

  const std::string yaml_string = R"(
                                    range: 1.0
                                    border_fraction: 0.04
                                    min_valid_path_fraction: 0.05
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<LBKPIECE1Configurator>();
    EXPECT_NEAR(configurator.range, 1.0, 1e-6);
    EXPECT_NEAR(configurator.border_fraction, 0.04, 1e-6);
    EXPECT_NEAR(configurator.min_valid_path_fraction, 0.05, 1e-6);
  }

  {  // encode
    LBKPIECE1Configurator configurator;
    configurator.range = 1.0;
    configurator.border_fraction = 0.04;
    configurator.min_valid_path_fraction = 0.05;
    YAML::Node n(configurator);
    EXPECT_NEAR(n["range"].as<double>(), 1.0, 1e-6);
    EXPECT_NEAR(n["border_fraction"].as<double>(), 0.04, 1e-6);
    EXPECT_NEAR(n["min_valid_path_fraction"].as<double>(), 0.05, 1e-6);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLBKPIECE1ConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    BKPIECE1Configurator configurator;
    EXPECT_NEAR(configurator.range, 0, 1e-6);
    EXPECT_NEAR(configurator.border_fraction, 0.9, 1e-6);
    EXPECT_NEAR(configurator.failed_expansion_score_factor, 0.5, 1e-6);
    EXPECT_NEAR(configurator.min_valid_path_fraction, 0.5, 1e-6);
  }

  const std::string yaml_string = R"(
                                    range: 1.0
                                    border_fraction: 0.04
                                    failed_expansion_score_factor: 0.6
                                    min_valid_path_fraction: 0.05
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<BKPIECE1Configurator>();
    EXPECT_NEAR(configurator.range, 1.0, 1e-6);
    EXPECT_NEAR(configurator.border_fraction, 0.04, 1e-6);
    EXPECT_NEAR(configurator.failed_expansion_score_factor, 0.6, 1e-6);
    EXPECT_NEAR(configurator.min_valid_path_fraction, 0.05, 1e-6);
  }

  {  // encode
    BKPIECE1Configurator configurator;
    configurator.range = 1.0;
    configurator.border_fraction = 0.04;
    configurator.failed_expansion_score_factor = 0.6;
    configurator.min_valid_path_fraction = 0.05;
    YAML::Node n(configurator);
    EXPECT_NEAR(n["range"].as<double>(), 1.0, 1e-6);
    EXPECT_NEAR(n["border_fraction"].as<double>(), 0.04, 1e-6);
    EXPECT_NEAR(n["failed_expansion_score_factor"].as<double>(), 0.6, 1e-6);
    EXPECT_NEAR(n["min_valid_path_fraction"].as<double>(), 0.05, 1e-6);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLKPIECE1ConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    KPIECE1Configurator configurator;
    EXPECT_NEAR(configurator.range, 0, 1e-6);
    EXPECT_NEAR(configurator.goal_bias, 0.05, 1e-6);
    EXPECT_NEAR(configurator.border_fraction, 0.9, 1e-6);
    EXPECT_NEAR(configurator.failed_expansion_score_factor, 0.5, 1e-6);
    EXPECT_NEAR(configurator.min_valid_path_fraction, 0.5, 1e-6);
  }

  const std::string yaml_string = R"(
                                    range: 1.0
                                    goal_bias: 0.04
                                    border_fraction: 0.04
                                    failed_expansion_score_factor: 0.6
                                    min_valid_path_fraction: 0.05
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<KPIECE1Configurator>();
    EXPECT_NEAR(configurator.range, 1.0, 1e-6);
    EXPECT_NEAR(configurator.goal_bias, 0.04, 1e-6);
    EXPECT_NEAR(configurator.border_fraction, 0.04, 1e-6);
    EXPECT_NEAR(configurator.failed_expansion_score_factor, 0.6, 1e-6);
    EXPECT_NEAR(configurator.min_valid_path_fraction, 0.05, 1e-6);
  }

  {  // encode
    KPIECE1Configurator configurator;
    configurator.range = 1.0;
    configurator.goal_bias = 0.04;
    configurator.border_fraction = 0.04;
    configurator.failed_expansion_score_factor = 0.6;
    configurator.min_valid_path_fraction = 0.05;
    YAML::Node n(configurator);
    EXPECT_NEAR(n["range"].as<double>(), 1.0, 1e-6);
    EXPECT_NEAR(n["goal_bias"].as<double>(), 0.04, 1e-6);
    EXPECT_NEAR(n["border_fraction"].as<double>(), 0.04, 1e-6);
    EXPECT_NEAR(n["failed_expansion_score_factor"].as<double>(), 0.6, 1e-6);
    EXPECT_NEAR(n["min_valid_path_fraction"].as<double>(), 0.05, 1e-6);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLBiTRRTConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    BiTRRTConfigurator configurator;
    EXPECT_NEAR(configurator.range, 0, 1e-6);
    EXPECT_NEAR(configurator.temp_change_factor, 0.1, 1e-6);
    EXPECT_EQ(configurator.cost_threshold, std::numeric_limits<double>::infinity());
    EXPECT_NEAR(configurator.init_temperature, 100.0, 1e-6);
    EXPECT_NEAR(configurator.frontier_threshold, 0.0, 1e-6);
    EXPECT_NEAR(configurator.frontier_node_ratio, 0.1, 1e-6);
  }

  const std::string yaml_string = R"(
                                    range: 1.0
                                    temp_change_factor: 0.04
                                    cost_threshold: 0.04
                                    init_temperature: 0.6
                                    frontier_threshold: 0.05
                                    frontier_node_ratio: 0.5
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<BiTRRTConfigurator>();
    EXPECT_NEAR(configurator.range, 1.0, 1e-6);
    EXPECT_NEAR(configurator.temp_change_factor, 0.04, 1e-6);
    EXPECT_NEAR(configurator.cost_threshold, 0.04, 1e-6);
    EXPECT_NEAR(configurator.init_temperature, 0.6, 1e-6);
    EXPECT_NEAR(configurator.frontier_threshold, 0.05, 1e-6);
    EXPECT_NEAR(configurator.frontier_node_ratio, 0.5, 1e-6);
  }

  {  // encode
    BiTRRTConfigurator configurator;
    configurator.range = 1.0;
    configurator.temp_change_factor = 0.04;
    configurator.cost_threshold = 0.04;
    configurator.init_temperature = 0.6;
    configurator.frontier_threshold = 0.05;
    configurator.frontier_node_ratio = 0.5;
    YAML::Node n(configurator);
    EXPECT_NEAR(n["range"].as<double>(), 1.0, 1e-6);
    EXPECT_NEAR(n["temp_change_factor"].as<double>(), 0.04, 1e-6);
    EXPECT_NEAR(n["cost_threshold"].as<double>(), 0.04, 1e-6);
    EXPECT_NEAR(n["init_temperature"].as<double>(), 0.6, 1e-6);
    EXPECT_NEAR(n["frontier_threshold"].as<double>(), 0.05, 1e-6);
    EXPECT_NEAR(n["frontier_node_ratio"].as<double>(), 0.5, 1e-6);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLRRTConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    RRTConfigurator configurator;

    EXPECT_NEAR(configurator.range, 0, 1e-6);
    EXPECT_NEAR(configurator.goal_bias, 0.05, 1e-6);
  }

  const std::string yaml_string = R"(
                                    range: 1.0
                                    goal_bias: 0.04
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<RRTConfigurator>();
    EXPECT_NEAR(configurator.range, 1.0, 1e-6);
    EXPECT_NEAR(configurator.goal_bias, 0.04, 1e-6);
  }

  {  // encode
    RRTConfigurator configurator;
    configurator.range = 1.0;
    configurator.goal_bias = 0.04;
    YAML::Node n(configurator);
    EXPECT_NEAR(n["range"].as<double>(), 1.0, 1e-6);
    EXPECT_NEAR(n["goal_bias"].as<double>(), 0.04, 1e-6);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLRRTConnectConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    RRTConnectConfigurator configurator;
    EXPECT_NEAR(configurator.range, 0, 1e-6);
  }

  const std::string yaml_string = R"(range: 1.0
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<RRTConnectConfigurator>();
    EXPECT_NEAR(configurator.range, 1.0, 1e-6);
  }

  {  // encode
    RRTConnectConfigurator configurator;
    configurator.range = 1.0;
    YAML::Node n(configurator);
    EXPECT_NEAR(n["range"].as<double>(), 1.0, 1e-6);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLRRTstarConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    RRTstarConfigurator configurator;
    EXPECT_NEAR(configurator.range, 0, 1e-6);
    EXPECT_NEAR(configurator.goal_bias, 0.05, 1e-6);
    EXPECT_EQ(configurator.delay_collision_checking, true);
  }

  const std::string yaml_string = R"(
                                    range: 1.0
                                    goal_bias: 0.04
                                    delay_collision_checking: false
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<RRTstarConfigurator>();
    EXPECT_NEAR(configurator.range, 1.0, 1e-6);
    EXPECT_NEAR(configurator.goal_bias, 0.04, 1e-6);
    EXPECT_EQ(configurator.delay_collision_checking, false);
  }

  {  // encode
    RRTstarConfigurator configurator;
    configurator.range = 1.0;
    configurator.goal_bias = 0.04;
    configurator.delay_collision_checking = false;
    YAML::Node n(configurator);
    EXPECT_NEAR(n["range"].as<double>(), 1.0, 1e-6);
    EXPECT_NEAR(n["goal_bias"].as<double>(), 0.04, 1e-6);
    EXPECT_EQ(n["delay_collision_checking"].as<bool>(), false);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLTRRTConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    TRRTConfigurator configurator;
    EXPECT_NEAR(configurator.range, 0, 1e-6);
    EXPECT_NEAR(configurator.temp_change_factor, 2.0, 1e-6);
    EXPECT_NEAR(configurator.goal_bias, 0.05, 1e-6);
    EXPECT_NEAR(configurator.init_temperature, 10e-6, 1e-6);
    EXPECT_NEAR(configurator.frontier_threshold, 0.0, 1e-6);
    EXPECT_NEAR(configurator.frontier_node_ratio, 0.1, 1e-6);
  }

  const std::string yaml_string = R"(
                                    range: 1.0
                                    goal_bias: 0.03
                                    temp_change_factor: 0.04
                                    init_temperature: 0.6
                                    frontier_threshold: 0.05
                                    frontier_node_ratio: 0.5
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<TRRTConfigurator>();
    EXPECT_NEAR(configurator.range, 1.0, 1e-6);
    EXPECT_NEAR(configurator.goal_bias, 0.03, 1e-6);
    EXPECT_NEAR(configurator.temp_change_factor, 0.04, 1e-6);
    EXPECT_NEAR(configurator.init_temperature, 0.6, 1e-6);
    EXPECT_NEAR(configurator.frontier_threshold, 0.05, 1e-6);
    EXPECT_NEAR(configurator.frontier_node_ratio, 0.5, 1e-6);
  }

  {  // encode
    TRRTConfigurator configurator;
    configurator.range = 1.0;
    configurator.goal_bias = 0.03;
    configurator.temp_change_factor = 0.04;
    configurator.init_temperature = 0.6;
    configurator.frontier_threshold = 0.05;
    configurator.frontier_node_ratio = 0.5;
    YAML::Node n(configurator);
    EXPECT_NEAR(n["range"].as<double>(), 1.0, 1e-6);
    EXPECT_NEAR(n["goal_bias"].as<double>(), 0.03, 1e-6);
    EXPECT_NEAR(n["goal_bias"].as<double>(), 0.03, 1e-6);
    EXPECT_NEAR(n["temp_change_factor"].as<double>(), 0.04, 1e-6);
    EXPECT_NEAR(n["init_temperature"].as<double>(), 0.6, 1e-6);
    EXPECT_NEAR(n["frontier_threshold"].as<double>(), 0.05, 1e-6);
    EXPECT_NEAR(n["frontier_node_ratio"].as<double>(), 0.5, 1e-6);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLPRMConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    PRMConfigurator configurator;
    EXPECT_EQ(configurator.max_nearest_neighbors, 10);
  }

  const std::string yaml_string = R"(max_nearest_neighbors: 1
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<PRMConfigurator>();
    EXPECT_EQ(configurator.max_nearest_neighbors, 1);
  }

  {  // encode
    PRMConfigurator configurator;
    configurator.max_nearest_neighbors = 1;
    YAML::Node n(configurator);
    EXPECT_EQ(n["max_nearest_neighbors"].as<int>(), 1);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLPRMstarConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    PRMstarConfigurator configurator;
  }

  const std::string yaml_string{ "~" };
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<PRMstarConfigurator>();
  }

  {  // encode
    PRMstarConfigurator configurator;
    YAML::Node n(configurator);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLLazyPRMstarConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    LazyPRMstarConfigurator configurator;
  }

  const std::string yaml_string{ "~" };
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<LazyPRMstarConfigurator>();
  }

  {  // encode
    LazyPRMstarConfigurator configurator;
    YAML::Node n(configurator);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLSPARSConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor
    SPARSConfigurator configurator;

    EXPECT_EQ(configurator.max_failures, 1000);
    EXPECT_NEAR(configurator.dense_delta_fraction, 0.001, 1e-6);
    EXPECT_NEAR(configurator.sparse_delta_fraction, 0.25, 1e-6);
    EXPECT_NEAR(configurator.stretch_factor, 3, 1e-6);
  }

  const std::string yaml_string = R"(
                                     max_failures: 1
                                     dense_delta_fraction: 0.5
                                     sparse_delta_fraction: 0.4
                                     stretch_factor: 0.3
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<SPARSConfigurator>();
    EXPECT_EQ(configurator.max_failures, 1);
    EXPECT_NEAR(configurator.dense_delta_fraction, 0.5, 1e-6);
    EXPECT_NEAR(configurator.sparse_delta_fraction, 0.4, 1e-6);
    EXPECT_NEAR(configurator.stretch_factor, 0.3, 1e-6);
  }

  {  // encode
    SPARSConfigurator configurator;
    configurator.max_failures = 1;
    configurator.dense_delta_fraction = 0.5;
    configurator.sparse_delta_fraction = 0.4;
    configurator.stretch_factor = 0.3;

    YAML::Node n(configurator);
    EXPECT_EQ(n["max_failures"].as<int>(), 1);
    EXPECT_NEAR(n["dense_delta_fraction"].as<double>(), 0.5, 1e-6);
    EXPECT_NEAR(n["sparse_delta_fraction"].as<double>(), 0.4, 1e-6);
    EXPECT_NEAR(n["stretch_factor"].as<double>(), 0.3, 1e-6);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLBITstarConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor: OMPL 1.7 defaults
    BITstarConfigurator configurator;
    EXPECT_NEAR(configurator.rewire_factor, 1.1, YAML_TEST_TOLERANCE);
    EXPECT_EQ(configurator.average_num_of_allowed_failed_attempts_when_sampling, 2);
    EXPECT_EQ(configurator.samples_per_batch, 100);
    EXPECT_EQ(configurator.use_k_nearest, true);
    EXPECT_EQ(configurator.pruning, true);
    EXPECT_NEAR(configurator.prune_threshold_fraction, 0.05, YAML_TEST_TOLERANCE);
    EXPECT_EQ(configurator.just_in_time_sampling, false);
    EXPECT_EQ(configurator.drop_samples_on_prune, false);
    EXPECT_EQ(configurator.stop_on_soln_improvement, false);
    EXPECT_EQ(configurator.consider_approximate_solutions, false);
    EXPECT_EQ(configurator.getType(), OMPLPlannerType::BITstar);
  }

  const std::string yaml_string = R"(
                                     rewire_factor: 1.5
                                     average_num_of_allowed_failed_attempts_when_sampling: 7
                                     samples_per_batch: 250
                                     use_k_nearest: false
                                     pruning: false
                                     prune_threshold_fraction: 0.2
                                     just_in_time_sampling: true
                                     drop_samples_on_prune: true
                                     stop_on_soln_improvement: true
                                     consider_approximate_solutions: true
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<BITstarConfigurator>();
    EXPECT_NEAR(configurator.rewire_factor, 1.5, YAML_TEST_TOLERANCE);
    EXPECT_EQ(configurator.average_num_of_allowed_failed_attempts_when_sampling, 7);
    EXPECT_EQ(configurator.samples_per_batch, 250);
    EXPECT_EQ(configurator.use_k_nearest, false);
    EXPECT_EQ(configurator.pruning, false);
    EXPECT_NEAR(configurator.prune_threshold_fraction, 0.2, YAML_TEST_TOLERANCE);
    EXPECT_EQ(configurator.just_in_time_sampling, true);
    EXPECT_EQ(configurator.drop_samples_on_prune, true);
    EXPECT_EQ(configurator.stop_on_soln_improvement, true);
    EXPECT_EQ(configurator.consider_approximate_solutions, true);

    // encode and decode again: every field survives the round trip
    YAML::Node round_trip(configurator);
    auto decoded = round_trip.as<BITstarConfigurator>();
    EXPECT_NEAR(decoded.rewire_factor, configurator.rewire_factor, YAML_TEST_TOLERANCE);
    EXPECT_EQ(decoded.average_num_of_allowed_failed_attempts_when_sampling,
              configurator.average_num_of_allowed_failed_attempts_when_sampling);
    EXPECT_EQ(decoded.samples_per_batch, configurator.samples_per_batch);
    EXPECT_EQ(decoded.use_k_nearest, configurator.use_k_nearest);
    EXPECT_EQ(decoded.pruning, configurator.pruning);
    EXPECT_NEAR(decoded.prune_threshold_fraction, configurator.prune_threshold_fraction, YAML_TEST_TOLERANCE);
    EXPECT_EQ(decoded.just_in_time_sampling, configurator.just_in_time_sampling);
    EXPECT_EQ(decoded.drop_samples_on_prune, configurator.drop_samples_on_prune);
    EXPECT_EQ(decoded.stop_on_soln_improvement, configurator.stop_on_soln_improvement);
    EXPECT_EQ(decoded.consider_approximate_solutions, configurator.consider_approximate_solutions);
  }

  {  // encode
    BITstarConfigurator configurator;
    configurator.rewire_factor = 1.5;
    configurator.samples_per_batch = 250;
    configurator.stop_on_soln_improvement = true;

    YAML::Node n(configurator);
    EXPECT_NEAR(n["rewire_factor"].as<double>(), 1.5, YAML_TEST_TOLERANCE);
    EXPECT_EQ(n["average_num_of_allowed_failed_attempts_when_sampling"].as<std::size_t>(), 2);
    EXPECT_EQ(n["samples_per_batch"].as<unsigned int>(), 250);
    EXPECT_EQ(n["use_k_nearest"].as<bool>(), true);
    EXPECT_EQ(n["pruning"].as<bool>(), true);
    EXPECT_NEAR(n["prune_threshold_fraction"].as<double>(), 0.05, YAML_TEST_TOLERANCE);
    EXPECT_EQ(n["just_in_time_sampling"].as<bool>(), false);
    EXPECT_EQ(n["drop_samples_on_prune"].as<bool>(), false);
    EXPECT_EQ(n["stop_on_soln_improvement"].as<bool>(), true);
    EXPECT_EQ(n["consider_approximate_solutions"].as<bool>(), false);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLAITstarConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor: OMPL 1.7 defaults
    AITstarConfigurator configurator;
    EXPECT_EQ(configurator.batch_size, 100);
    EXPECT_NEAR(configurator.rewire_factor, 1.0, YAML_TEST_TOLERANCE);
    EXPECT_EQ(configurator.track_approximate_solutions, true);
    EXPECT_EQ(configurator.enable_pruning, true);
    EXPECT_EQ(configurator.use_k_nearest, true);
    EXPECT_EQ(configurator.max_number_of_goals, 10);
    EXPECT_EQ(configurator.getType(), OMPLPlannerType::AITstar);
  }

  const std::string yaml_string = R"(
                                     batch_size: 250
                                     rewire_factor: 1.5
                                     track_approximate_solutions: false
                                     enable_pruning: false
                                     use_k_nearest: false
                                     max_number_of_goals: 3
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<AITstarConfigurator>();
    EXPECT_EQ(configurator.batch_size, 250);
    EXPECT_NEAR(configurator.rewire_factor, 1.5, YAML_TEST_TOLERANCE);
    EXPECT_EQ(configurator.track_approximate_solutions, false);
    EXPECT_EQ(configurator.enable_pruning, false);
    EXPECT_EQ(configurator.use_k_nearest, false);
    EXPECT_EQ(configurator.max_number_of_goals, 3);

    // encode and decode again: every field survives the round trip
    YAML::Node round_trip(configurator);
    auto decoded = round_trip.as<AITstarConfigurator>();
    EXPECT_EQ(decoded.batch_size, configurator.batch_size);
    EXPECT_NEAR(decoded.rewire_factor, configurator.rewire_factor, YAML_TEST_TOLERANCE);
    EXPECT_EQ(decoded.track_approximate_solutions, configurator.track_approximate_solutions);
    EXPECT_EQ(decoded.enable_pruning, configurator.enable_pruning);
    EXPECT_EQ(decoded.use_k_nearest, configurator.use_k_nearest);
    EXPECT_EQ(decoded.max_number_of_goals, configurator.max_number_of_goals);
  }

  {  // encode
    AITstarConfigurator configurator;
    configurator.batch_size = 250;
    configurator.max_number_of_goals = 3;

    YAML::Node n(configurator);
    EXPECT_EQ(n["batch_size"].as<std::size_t>(), 250);
    EXPECT_NEAR(n["rewire_factor"].as<double>(), 1.0, YAML_TEST_TOLERANCE);
    EXPECT_EQ(n["track_approximate_solutions"].as<bool>(), true);
    EXPECT_EQ(n["enable_pruning"].as<bool>(), true);
    EXPECT_EQ(n["use_k_nearest"].as<bool>(), true);
    EXPECT_EQ(n["max_number_of_goals"].as<unsigned int>(), 3);
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLEITstarConfiguratorConversionsUnit)  // NOLINT
{
  {  // Constructor: OMPL 1.7 defaults
    EITstarConfigurator configurator;
    EXPECT_EQ(configurator.batch_size, 100);
    EXPECT_EQ(configurator.initial_number_of_sparse_collision_checks, 1);
    EXPECT_NEAR(configurator.radius_factor, 1.001, YAML_TEST_TOLERANCE);
    EXPECT_TRUE(std::isinf(configurator.suboptimality_factor));
    EXPECT_EQ(configurator.enable_pruning, true);
    EXPECT_EQ(configurator.track_approximate_solutions, true);
    EXPECT_EQ(configurator.use_k_nearest, true);
    EXPECT_EQ(configurator.max_number_of_goals, 1);
    EXPECT_EQ(configurator.getType(), OMPLPlannerType::EITstar);
  }

  const std::string yaml_string = R"(
                                     batch_size: 250
                                     initial_number_of_sparse_collision_checks: 4
                                     radius_factor: 1.5
                                     suboptimality_factor: 2.5
                                     enable_pruning: false
                                     track_approximate_solutions: false
                                     use_k_nearest: false
                                     max_number_of_goals: 3
                                    )";
  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<EITstarConfigurator>();
    EXPECT_EQ(configurator.batch_size, 250);
    EXPECT_EQ(configurator.initial_number_of_sparse_collision_checks, 4);
    EXPECT_NEAR(configurator.radius_factor, 1.5, YAML_TEST_TOLERANCE);
    EXPECT_NEAR(configurator.suboptimality_factor, 2.5, YAML_TEST_TOLERANCE);
    EXPECT_EQ(configurator.enable_pruning, false);
    EXPECT_EQ(configurator.track_approximate_solutions, false);
    EXPECT_EQ(configurator.use_k_nearest, false);
    EXPECT_EQ(configurator.max_number_of_goals, 3);

    // encode and decode again: every field survives the round trip
    YAML::Node round_trip(configurator);
    auto decoded = round_trip.as<EITstarConfigurator>();
    EXPECT_EQ(decoded.batch_size, configurator.batch_size);
    EXPECT_EQ(decoded.initial_number_of_sparse_collision_checks,
              configurator.initial_number_of_sparse_collision_checks);
    EXPECT_NEAR(decoded.radius_factor, configurator.radius_factor, YAML_TEST_TOLERANCE);
    EXPECT_NEAR(decoded.suboptimality_factor, configurator.suboptimality_factor, YAML_TEST_TOLERANCE);
    EXPECT_EQ(decoded.enable_pruning, configurator.enable_pruning);
    EXPECT_EQ(decoded.track_approximate_solutions, configurator.track_approximate_solutions);
    EXPECT_EQ(decoded.use_k_nearest, configurator.use_k_nearest);
    EXPECT_EQ(decoded.max_number_of_goals, configurator.max_number_of_goals);
  }

  {  // encode, including the infinite default suboptimality factor
    EITstarConfigurator configurator;
    configurator.batch_size = 250;
    configurator.max_number_of_goals = 3;

    YAML::Node n(configurator);
    EXPECT_EQ(n["batch_size"].as<unsigned int>(), 250);
    EXPECT_EQ(n["initial_number_of_sparse_collision_checks"].as<std::size_t>(), 1);
    EXPECT_NEAR(n["radius_factor"].as<double>(), 1.001, YAML_TEST_TOLERANCE);
    EXPECT_TRUE(std::isinf(n["suboptimality_factor"].as<double>()));
    EXPECT_EQ(n["enable_pruning"].as<bool>(), true);
    EXPECT_EQ(n["track_approximate_solutions"].as<bool>(), true);
    EXPECT_EQ(n["use_k_nearest"].as<bool>(), true);
    EXPECT_EQ(n["max_number_of_goals"].as<unsigned int>(), 3);

    auto decoded = YAML::Load(YAML::Dump(n)).as<EITstarConfigurator>();
    EXPECT_TRUE(std::isinf(decoded.suboptimality_factor));
  }
}

bool containsType(OMPLPlannerType type, const std::vector<std::shared_ptr<const OMPLPlannerConfigurator>>& planners)
{
  for (const auto& planner : planners)
  {
    if (planner->getType() == type)
    {
      return true;
    }
  }

  return false;
}

bool containsPlanner(const std::string& planner_type, YAML::Node n)
{
  return std::any_of(n.begin(), n.end(), [planner_type](const YAML::Node& n) { return n[planner_type]; });
}

TEST(OMPLYAMLTestFixture, OMPLYAMLOMPLSolverConfigConversionsUnit)  // NOLINT
{
  {  // Constructor
    OMPLSolverConfig configurator;

    EXPECT_NEAR(configurator.planning_time, 5.0, 1e-6);
    EXPECT_EQ(configurator.max_solutions, 10);
    EXPECT_EQ(configurator.simplify, false);
    EXPECT_NEAR(configurator.simplify_time, 0.0, 1e-6);
    EXPECT_EQ(configurator.optimize, true);
    EXPECT_EQ(configurator.planners.size(), 0);
  }

  const std::string yaml_string = R"(
                                     planning_time: 2.0
                                     max_solutions: 4
                                     simplify: true
                                     simplify_time: 0.5
                                     optimize: false
                                     planners:
                                       - SBLConfigurator: {}
                                       - ESTConfigurator: {}
                                       - LBKPIECE1Configurator: {}
                                       - BKPIECE1Configurator: {}
                                       - KPIECE1Configurator: {}
                                       - BiTRRTConfigurator: {}
                                       - RRTConfigurator: {}
                                       - RRTConnectConfigurator: {}
                                       - RRTstarConfigurator: {}
                                       - TRRTConfigurator: {}
                                       - PRMConfigurator: {}
                                       - PRMstarConfigurator: {}
                                       - LazyPRMstarConfigurator: {}
                                       - SPARSConfigurator: {}
                                       - BITstarConfigurator: {}
                                       - AITstarConfigurator: {}
                                       - EITstarConfigurator: {}
                                    )";

  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto configurator = n.as<OMPLSolverConfig>();
    EXPECT_NEAR(configurator.planning_time, 2.0, 1e-6);
    EXPECT_EQ(configurator.max_solutions, 4);
    EXPECT_EQ(configurator.simplify, true);
    EXPECT_NEAR(configurator.simplify_time, 0.5, 1e-6);
    EXPECT_EQ(configurator.optimize, false);
    EXPECT_EQ(containsType(OMPLPlannerType::SBL, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::EST, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::LBKPIECE1, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::BKPIECE1, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::KPIECE1, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::BiTRRT, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::RRT, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::RRTConnect, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::RRTstar, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::TRRT, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::PRM, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::PRMstar, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::LazyPRMstar, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::SPARS, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::BITstar, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::AITstar, configurator.planners), true);
    EXPECT_EQ(containsType(OMPLPlannerType::EITstar, configurator.planners), true);
  }

  {  // encode
    OMPLSolverConfig configurator;
    configurator.planning_time = 2.0;
    configurator.max_solutions = 4;
    configurator.simplify = true;
    configurator.simplify_time = 0.5;
    configurator.optimize = false;
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<SBLConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<ESTConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<LBKPIECE1Configurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<BKPIECE1Configurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<KPIECE1Configurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<BiTRRTConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<RRTConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<RRTConnectConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<RRTstarConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<TRRTConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<PRMConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<PRMstarConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<LazyPRMstarConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<SPARSConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<BITstarConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<AITstarConfigurator>()));
    configurator.planners.push_back(
        std::static_pointer_cast<const OMPLPlannerConfigurator>(std::make_shared<EITstarConfigurator>()));

    YAML::Node output_n(configurator);
    EXPECT_NEAR(output_n["planning_time"].as<double>(), 2.0, 1e-6);
    EXPECT_EQ(output_n["max_solutions"].as<int>(), 4);
    EXPECT_EQ(output_n["simplify"].as<bool>(), true);
    EXPECT_NEAR(output_n["simplify_time"].as<double>(), 0.5, 1e-6);
    EXPECT_EQ(output_n["optimize"].as<bool>(), false);
    EXPECT_TRUE(containsPlanner("SBLConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("ESTConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("LBKPIECE1Configurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("BKPIECE1Configurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("KPIECE1Configurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("BiTRRTConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("RRTConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("RRTConnectConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("RRTstarConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("TRRTConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("PRMConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("PRMstarConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("LazyPRMstarConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("SPARSConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("BITstarConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("AITstarConfigurator", output_n["planners"]));
    EXPECT_TRUE(containsPlanner("EITstarConfigurator", output_n["planners"]));
  }
}

TEST(OMPLYAMLTestFixture, OMPLYAMLOMPLSolverConfigCostTerminationConversionsUnit)  // NOLINT
{
  {  // Absent by default, in both directions
    YAML::Node n = YAML::Load(R"(planning_time: 2.0)");
    auto config = n.as<OMPLSolverConfig>();
    EXPECT_FALSE(config.cost_threshold.has_value());
    EXPECT_FALSE(config.cost_convergence.has_value());

    YAML::Node output_n(OMPLSolverConfig{});
    EXPECT_FALSE(output_n["cost_threshold"]);
    EXPECT_FALSE(output_n["cost_convergence"]);
  }

  const std::string yaml_string = R"(
                                     cost_threshold: 2.5
                                     cost_convergence:
                                       solutions_window: 20
                                       epsilon: 0.05
                                    )";

  {  // decode
    YAML::Node n = YAML::Load(yaml_string);
    auto config = n.as<OMPLSolverConfig>();
    ASSERT_TRUE(config.cost_threshold.has_value());
    EXPECT_NEAR(*config.cost_threshold, 2.5, 1e-6);
    ASSERT_TRUE(config.cost_convergence.has_value());
    EXPECT_EQ(config.cost_convergence->solutions_window, 20U);
    EXPECT_NEAR(config.cost_convergence->epsilon, 0.05, 1e-6);
  }

  {  // decode: an empty cost_convergence map enables convergence with OMPL's defaults
    YAML::Node n = YAML::Load(R"(cost_convergence: {})");
    auto config = n.as<OMPLSolverConfig>();
    ASSERT_TRUE(config.cost_convergence.has_value());
    EXPECT_EQ(*config.cost_convergence, OMPLCostConvergence{});
  }

  {  // encode
    OMPLSolverConfig config;
    config.cost_threshold = 2.5;
    config.cost_convergence = OMPLCostConvergence{};
    config.cost_convergence->solutions_window = 20;
    config.cost_convergence->epsilon = 0.05;

    YAML::Node output_n(config);
    EXPECT_NEAR(output_n["cost_threshold"].as<double>(), 2.5, 1e-6);
    EXPECT_EQ(output_n["cost_convergence"]["solutions_window"].as<std::size_t>(), 20U);
    EXPECT_NEAR(output_n["cost_convergence"]["epsilon"].as<double>(), 0.05, 1e-6);

    // round trip
    EXPECT_EQ(output_n.as<OMPLSolverConfig>(), config);
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
