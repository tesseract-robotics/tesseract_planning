/**
 * @file yaml_extensions.h
 * @brief YAML Type conversions for OMPL types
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
#ifndef TESSERACT_MOTION_PLANNING_YAML_EXTENSIONS_H
#define TESSERACT_MOTION_PLANNING_YAML_EXTENSIONS_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <yaml-cpp/yaml.h>
#include <set>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/plugin_info.h>
#include <tesseract/motion_planners/ompl/ompl_solver_config.h>
#include <tesseract/motion_planners/ompl/profile/ompl_real_vector_move_profile.h>
#include <tesseract/motion_planners/ompl/ompl_planner_configurator.h>
#include <tesseract/common/profile_plugin_factory.h>

namespace YAML
{
//=========================== SBLConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::SBLConfigurator>
{
  static Node encode(const tesseract::motion_planners::SBLConfigurator& rhs)
  {
    Node node;
    node["range"] = rhs.range;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::SBLConfigurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["range"])
      rhs.range = n.as<double>();
    return true;
  }
};

//=========================== ESTConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::ESTConfigurator>
{
  static Node encode(const tesseract::motion_planners::ESTConfigurator& rhs)
  {
    Node node;
    node["range"] = rhs.range;
    node["goal_bias"] = rhs.goal_bias;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::ESTConfigurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["range"])
      rhs.range = n.as<double>();
    if (const YAML::Node& n = node["goal_bias"])
      rhs.goal_bias = n.as<double>();
    return true;
  }
};

//=========================== LBKPIECE1Configurator ===========================
template <>
struct convert<tesseract::motion_planners::LBKPIECE1Configurator>
{
  static Node encode(const tesseract::motion_planners::LBKPIECE1Configurator& rhs)
  {
    Node node;
    node["range"] = rhs.range;
    node["border_fraction"] = rhs.border_fraction;
    node["min_valid_path_fraction"] = rhs.min_valid_path_fraction;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::LBKPIECE1Configurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["range"])
      rhs.range = n.as<double>();
    if (const YAML::Node& n = node["border_fraction"])
      rhs.border_fraction = n.as<double>();
    if (const YAML::Node& n = node["min_valid_path_fraction"])
      rhs.min_valid_path_fraction = n.as<double>();
    return true;
  }
};

//=========================== BKPIECE1Configurator ===========================
template <>
struct convert<tesseract::motion_planners::BKPIECE1Configurator>
{
  static Node encode(const tesseract::motion_planners::BKPIECE1Configurator& rhs)
  {
    Node node;
    node["range"] = rhs.range;
    node["border_fraction"] = rhs.border_fraction;
    node["failed_expansion_score_factor"] = rhs.failed_expansion_score_factor;
    node["min_valid_path_fraction"] = rhs.min_valid_path_fraction;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::BKPIECE1Configurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["range"])
      rhs.range = n.as<double>();
    if (const YAML::Node& n = node["border_fraction"])
      rhs.border_fraction = n.as<double>();
    if (const YAML::Node& n = node["min_valid_path_fraction"])
      rhs.min_valid_path_fraction = n.as<double>();
    if (const YAML::Node& n = node["failed_expansion_score_factor"])
      rhs.failed_expansion_score_factor = n.as<double>();
    return true;
  }
};

//=========================== KPIECE1Configurator ===========================
template <>
struct convert<tesseract::motion_planners::KPIECE1Configurator>
{
  static Node encode(const tesseract::motion_planners::KPIECE1Configurator& rhs)
  {
    Node node;
    node["range"] = rhs.range;
    node["goal_bias"] = rhs.goal_bias;
    node["border_fraction"] = rhs.border_fraction;
    node["failed_expansion_score_factor"] = rhs.failed_expansion_score_factor;
    node["min_valid_path_fraction"] = rhs.min_valid_path_fraction;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::KPIECE1Configurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["range"])
      rhs.range = n.as<double>();
    if (const YAML::Node& n = node["border_fraction"])
      rhs.border_fraction = n.as<double>();
    if (const YAML::Node& n = node["min_valid_path_fraction"])
      rhs.min_valid_path_fraction = n.as<double>();
    if (const YAML::Node& n = node["failed_expansion_score_factor"])
      rhs.failed_expansion_score_factor = n.as<double>();
    if (const YAML::Node& n = node["goal_bias"])
      rhs.goal_bias = n.as<double>();
    return true;
  }
};

//=========================== BiTRRTConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::BiTRRTConfigurator>
{
  static Node encode(const tesseract::motion_planners::BiTRRTConfigurator& rhs)
  {
    Node node;
    node["range"] = rhs.range;
    node["temp_change_factor"] = rhs.temp_change_factor;
    node["cost_threshold"] = rhs.cost_threshold;
    node["init_temperature"] = rhs.init_temperature;
    node["frontier_threshold"] = rhs.frontier_threshold;
    node["frontier_node_ratio"] = rhs.frontier_node_ratio;

    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::BiTRRTConfigurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["range"])
      rhs.range = n.as<double>();
    if (const YAML::Node& n = node["temp_change_factor"])
      rhs.temp_change_factor = n.as<double>();
    if (const YAML::Node& n = node["cost_threshold"])
      rhs.cost_threshold = n.as<double>();
    if (const YAML::Node& n = node["init_temperature"])
      rhs.init_temperature = n.as<double>();
    if (const YAML::Node& n = node["frontier_threshold"])
      rhs.frontier_threshold = n.as<double>();
    if (const YAML::Node& n = node["frontier_node_ratio"])
      rhs.frontier_node_ratio = n.as<double>();
    return true;
  }
};

//=========================== RRTConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::RRTConfigurator>
{
  static Node encode(const tesseract::motion_planners::RRTConfigurator& rhs)
  {
    Node node;
    node["range"] = rhs.range;
    node["goal_bias"] = rhs.goal_bias;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::RRTConfigurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["range"])
      rhs.range = n.as<double>();
    if (const YAML::Node& n = node["goal_bias"])
      rhs.goal_bias = n.as<double>();
    return true;
  }
};

//=========================== RRTConnectConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::RRTConnectConfigurator>
{
  static Node encode(const tesseract::motion_planners::RRTConnectConfigurator& rhs)
  {
    Node node;
    node["range"] = rhs.range;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::RRTConnectConfigurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["range"])
      rhs.range = n.as<double>();
    return true;
  }
};

//=========================== RRTstarConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::RRTstarConfigurator>
{
  static Node encode(const tesseract::motion_planners::RRTstarConfigurator& rhs)
  {
    Node node;
    node["range"] = rhs.range;
    node["goal_bias"] = rhs.goal_bias;
    node["delay_collision_checking"] = rhs.delay_collision_checking;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::RRTstarConfigurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["range"])
      rhs.range = n.as<double>();
    if (const YAML::Node& n = node["goal_bias"])
      rhs.goal_bias = n.as<double>();
    if (const YAML::Node& n = node["delay_collision_checking"])
      rhs.delay_collision_checking = n.as<bool>();
    return true;
  }
};

//=========================== TRRTConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::TRRTConfigurator>
{
  static Node encode(const tesseract::motion_planners::TRRTConfigurator& rhs)
  {
    Node node;
    node["range"] = rhs.range;
    node["goal_bias"] = rhs.goal_bias;
    node["temp_change_factor"] = rhs.temp_change_factor;
    node["init_temperature"] = rhs.init_temperature;
    node["frontier_threshold"] = rhs.frontier_threshold;
    node["frontier_node_ratio"] = rhs.frontier_node_ratio;

    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::TRRTConfigurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["range"])
      rhs.range = n.as<double>();
    if (const YAML::Node& n = node["goal_bias"])
      rhs.goal_bias = n.as<double>();
    if (const YAML::Node& n = node["temp_change_factor"])
      rhs.temp_change_factor = n.as<double>();
    if (const YAML::Node& n = node["init_temperature"])
      rhs.init_temperature = n.as<double>();
    if (const YAML::Node& n = node["frontier_threshold"])
      rhs.frontier_threshold = n.as<double>();
    if (const YAML::Node& n = node["frontier_node_ratio"])
      rhs.frontier_node_ratio = n.as<double>();
    return true;
  }
};

//=========================== PRMConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::PRMConfigurator>
{
  static Node encode(const tesseract::motion_planners::PRMConfigurator& rhs)
  {
    Node node;
    node["max_nearest_neighbors"] = rhs.max_nearest_neighbors;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::PRMConfigurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["max_nearest_neighbors"])
      rhs.max_nearest_neighbors = n.as<int>();
    return true;
  }
};

//=========================== PRMstarConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::PRMstarConfigurator>
{
  static Node encode(const tesseract::motion_planners::PRMstarConfigurator& /*rhs*/)
  {
    Node node;
    return node;
  }

  static bool decode(const Node& /*node*/, tesseract::motion_planners::PRMstarConfigurator& /*rhs*/)
  {
    // Check for required entries
    return true;
  }
};

//=========================== LazyPRMstarConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::LazyPRMstarConfigurator>
{
  static Node encode(const tesseract::motion_planners::LazyPRMstarConfigurator& /*rhs*/)
  {
    Node node;
    return node;
  }

  static bool decode(const Node& /*node*/, tesseract::motion_planners::LazyPRMstarConfigurator&)
  {
    // Check for required entries
    return true;
  } /*rhs*/
};

//=========================== SPARSConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::SPARSConfigurator>
{
  static Node encode(const tesseract::motion_planners::SPARSConfigurator& rhs)
  {
    Node node;
    node["max_failures"] = rhs.max_failures;
    node["dense_delta_fraction"] = rhs.dense_delta_fraction;
    node["sparse_delta_fraction"] = rhs.sparse_delta_fraction;
    node["stretch_factor"] = rhs.stretch_factor;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::SPARSConfigurator& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["max_failures"])
      rhs.max_failures = n.as<int>();
    if (const YAML::Node& n = node["dense_delta_fraction"])
      rhs.dense_delta_fraction = n.as<double>();
    if (const YAML::Node& n = node["sparse_delta_fraction"])
      rhs.sparse_delta_fraction = n.as<double>();
    if (const YAML::Node& n = node["stretch_factor"])
      rhs.stretch_factor = n.as<double>();
    return true;
  }
};

//=========================== BITstarConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::BITstarConfigurator>
{
  static Node encode(const tesseract::motion_planners::BITstarConfigurator& rhs)
  {
    Node node;
    node["rewire_factor"] = rhs.rewire_factor;
    node["average_num_of_allowed_failed_attempts_when_sampling"] =
        rhs.average_num_of_allowed_failed_attempts_when_sampling;
    node["samples_per_batch"] = rhs.samples_per_batch;
    node["use_k_nearest"] = rhs.use_k_nearest;
    node["pruning"] = rhs.pruning;
    node["prune_threshold_fraction"] = rhs.prune_threshold_fraction;
    node["just_in_time_sampling"] = rhs.just_in_time_sampling;
    node["drop_samples_on_prune"] = rhs.drop_samples_on_prune;
    node["stop_on_soln_improvement"] = rhs.stop_on_soln_improvement;
    node["consider_approximate_solutions"] = rhs.consider_approximate_solutions;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::BITstarConfigurator& rhs)
  {
    if (const YAML::Node& n = node["rewire_factor"])
      rhs.rewire_factor = n.as<double>();
    if (const YAML::Node& n = node["average_num_of_allowed_failed_attempts_when_sampling"])
      rhs.average_num_of_allowed_failed_attempts_when_sampling = n.as<std::size_t>();
    if (const YAML::Node& n = node["samples_per_batch"])
      rhs.samples_per_batch = n.as<unsigned int>();
    if (const YAML::Node& n = node["use_k_nearest"])
      rhs.use_k_nearest = n.as<bool>();
    if (const YAML::Node& n = node["pruning"])
      rhs.pruning = n.as<bool>();
    if (const YAML::Node& n = node["prune_threshold_fraction"])
      rhs.prune_threshold_fraction = n.as<double>();
    if (const YAML::Node& n = node["just_in_time_sampling"])
      rhs.just_in_time_sampling = n.as<bool>();
    if (const YAML::Node& n = node["drop_samples_on_prune"])
      rhs.drop_samples_on_prune = n.as<bool>();
    if (const YAML::Node& n = node["stop_on_soln_improvement"])
      rhs.stop_on_soln_improvement = n.as<bool>();
    if (const YAML::Node& n = node["consider_approximate_solutions"])
      rhs.consider_approximate_solutions = n.as<bool>();
    return true;
  }
};

//=========================== AITstarConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::AITstarConfigurator>
{
  static Node encode(const tesseract::motion_planners::AITstarConfigurator& rhs)
  {
    Node node;
    node["batch_size"] = rhs.batch_size;
    node["rewire_factor"] = rhs.rewire_factor;
    node["track_approximate_solutions"] = rhs.track_approximate_solutions;
    node["enable_pruning"] = rhs.enable_pruning;
    node["use_k_nearest"] = rhs.use_k_nearest;
    node["max_number_of_goals"] = rhs.max_number_of_goals;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::AITstarConfigurator& rhs)
  {
    if (const YAML::Node& n = node["batch_size"])
      rhs.batch_size = n.as<std::size_t>();
    if (const YAML::Node& n = node["rewire_factor"])
      rhs.rewire_factor = n.as<double>();
    if (const YAML::Node& n = node["track_approximate_solutions"])
      rhs.track_approximate_solutions = n.as<bool>();
    if (const YAML::Node& n = node["enable_pruning"])
      rhs.enable_pruning = n.as<bool>();
    if (const YAML::Node& n = node["use_k_nearest"])
      rhs.use_k_nearest = n.as<bool>();
    if (const YAML::Node& n = node["max_number_of_goals"])
      rhs.max_number_of_goals = n.as<unsigned int>();
    return true;
  }
};

//=========================== EITstarConfigurator ===========================
template <>
struct convert<tesseract::motion_planners::EITstarConfigurator>
{
  static Node encode(const tesseract::motion_planners::EITstarConfigurator& rhs)
  {
    Node node;
    node["batch_size"] = rhs.batch_size;
    node["initial_number_of_sparse_collision_checks"] = rhs.initial_number_of_sparse_collision_checks;
    node["radius_factor"] = rhs.radius_factor;
    node["suboptimality_factor"] = rhs.suboptimality_factor;
    node["enable_pruning"] = rhs.enable_pruning;
    node["track_approximate_solutions"] = rhs.track_approximate_solutions;
    node["use_k_nearest"] = rhs.use_k_nearest;
    node["max_number_of_goals"] = rhs.max_number_of_goals;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::EITstarConfigurator& rhs)
  {
    if (const YAML::Node& n = node["batch_size"])
      rhs.batch_size = n.as<unsigned int>();
    if (const YAML::Node& n = node["initial_number_of_sparse_collision_checks"])
      rhs.initial_number_of_sparse_collision_checks = n.as<std::size_t>();
    if (const YAML::Node& n = node["radius_factor"])
      rhs.radius_factor = n.as<double>();
    if (const YAML::Node& n = node["suboptimality_factor"])
      rhs.suboptimality_factor = n.as<double>();
    if (const YAML::Node& n = node["enable_pruning"])
      rhs.enable_pruning = n.as<bool>();
    if (const YAML::Node& n = node["track_approximate_solutions"])
      rhs.track_approximate_solutions = n.as<bool>();
    if (const YAML::Node& n = node["use_k_nearest"])
      rhs.use_k_nearest = n.as<bool>();
    if (const YAML::Node& n = node["max_number_of_goals"])
      rhs.max_number_of_goals = n.as<unsigned int>();
    return true;
  }
};

//=========================== OMPLPlannerConfigurator ===========================
template <>
struct convert<std::vector<std::shared_ptr<const tesseract::motion_planners::OMPLPlannerConfigurator>>>
{
  static Node encode(const std::vector<std::shared_ptr<const tesseract::motion_planners::OMPLPlannerConfigurator>>& rhs)
  {
    Node node;
    for (const auto& ompl_configurator : rhs)
    {
      Node p_node;
      switch (ompl_configurator->getType())
      {
        case tesseract::motion_planners::OMPLPlannerType::SBL:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::SBLConfigurator>(ompl_configurator);
          p_node["SBLConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::EST:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::ESTConfigurator>(ompl_configurator);
          p_node["ESTConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::LBKPIECE1:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::LBKPIECE1Configurator>(ompl_configurator);
          p_node["LBKPIECE1Configurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::BKPIECE1:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::BKPIECE1Configurator>(ompl_configurator);
          p_node["BKPIECE1Configurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::KPIECE1:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::KPIECE1Configurator>(ompl_configurator);
          p_node["KPIECE1Configurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::BiTRRT:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::BiTRRTConfigurator>(ompl_configurator);
          p_node["BiTRRTConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::RRT:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::RRTConfigurator>(ompl_configurator);
          p_node["RRTConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::RRTConnect:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::RRTConnectConfigurator>(ompl_configurator);
          p_node["RRTConnectConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::RRTstar:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::RRTstarConfigurator>(ompl_configurator);
          p_node["RRTstarConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::TRRT:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::TRRTConfigurator>(ompl_configurator);
          p_node["TRRTConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::PRM:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::PRMConfigurator>(ompl_configurator);
          p_node["PRMConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::PRMstar:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::PRMstarConfigurator>(ompl_configurator);
          p_node["PRMstarConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::LazyPRMstar:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::LazyPRMstarConfigurator>(ompl_configurator);
          p_node["LazyPRMstarConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::SPARS:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::SPARSConfigurator>(ompl_configurator);
          p_node["SPARSConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::BITstar:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::BITstarConfigurator>(ompl_configurator);
          p_node["BITstarConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::AITstar:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::AITstarConfigurator>(ompl_configurator);
          p_node["AITstarConfigurator"] = *planner;
          break;
        }
        case tesseract::motion_planners::OMPLPlannerType::EITstar:
        {
          auto planner =
              std::dynamic_pointer_cast<const tesseract::motion_planners::EITstarConfigurator>(ompl_configurator);
          p_node["EITstarConfigurator"] = *planner;
          break;
        }
        default:
          throw std::runtime_error("Unsupported OMPLConfigurator");
      }
      node.push_back(p_node);
    }

    return node;
  }

  static bool decode(const Node& node,
                     std::vector<std::shared_ptr<const tesseract::motion_planners::OMPLPlannerConfigurator>>& rhs)
  {
    // Check for required entries
    for (const auto& planner : node)
    {
      if (const YAML::Node& n = planner["SBLConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::SBLConfigurator>(
            n.as<tesseract::motion_planners::SBLConfigurator>()));
      }
      else if (const YAML::Node& n = planner["ESTConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::ESTConfigurator>(
            n.as<tesseract::motion_planners::ESTConfigurator>()));
      }
      else if (const YAML::Node& n = planner["LBKPIECE1Configurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::LBKPIECE1Configurator>(
            n.as<tesseract::motion_planners::LBKPIECE1Configurator>()));
      }
      else if (const YAML::Node& n = planner["BKPIECE1Configurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::BKPIECE1Configurator>(
            n.as<tesseract::motion_planners::BKPIECE1Configurator>()));
      }
      else if (const YAML::Node& n = planner["KPIECE1Configurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::KPIECE1Configurator>(
            n.as<tesseract::motion_planners::KPIECE1Configurator>()));
      }
      else if (const YAML::Node& n = planner["BiTRRTConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::BiTRRTConfigurator>(
            n.as<tesseract::motion_planners::BiTRRTConfigurator>()));
      }
      else if (const YAML::Node& n = planner["RRTConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::RRTConfigurator>(
            n.as<tesseract::motion_planners::RRTConfigurator>()));
      }
      else if (const YAML::Node& n = planner["RRTConnectConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::RRTConnectConfigurator>(
            n.as<tesseract::motion_planners::RRTConnectConfigurator>()));
      }
      else if (const YAML::Node& n = planner["RRTstarConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::RRTstarConfigurator>(
            n.as<tesseract::motion_planners::RRTstarConfigurator>()));
      }
      else if (const YAML::Node& n = planner["TRRTConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::TRRTConfigurator>(
            n.as<tesseract::motion_planners::TRRTConfigurator>()));
      }
      else if (const YAML::Node& n = planner["PRMConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::PRMConfigurator>(
            n.as<tesseract::motion_planners::PRMConfigurator>()));
      }
      else if (const YAML::Node& n = planner["PRMstarConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::PRMstarConfigurator>(
            n.as<tesseract::motion_planners::PRMstarConfigurator>()));
      }
      else if (const YAML::Node& n = planner["LazyPRMstarConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::LazyPRMstarConfigurator>(
            n.as<tesseract::motion_planners::LazyPRMstarConfigurator>()));
      }
      else if (const YAML::Node& n = planner["SPARSConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::SPARSConfigurator>(
            n.as<tesseract::motion_planners::SPARSConfigurator>()));
      }
      else if (const YAML::Node& n = planner["BITstarConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::BITstarConfigurator>(
            n.as<tesseract::motion_planners::BITstarConfigurator>()));
      }
      else if (const YAML::Node& n = planner["AITstarConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::AITstarConfigurator>(
            n.as<tesseract::motion_planners::AITstarConfigurator>()));
      }
      else if (const YAML::Node& n = planner["EITstarConfigurator"])
      {
        rhs.push_back(std::make_shared<tesseract::motion_planners::EITstarConfigurator>(
            n.as<tesseract::motion_planners::EITstarConfigurator>()));
      }
    }

    return true;
  }
};

//=========================== OMPLCostConvergence ===========================
template <>
struct convert<tesseract::motion_planners::OMPLCostConvergence>
{
  static Node encode(const tesseract::motion_planners::OMPLCostConvergence& rhs)
  {
    Node node;
    node["solutions_window"] = rhs.solutions_window;
    node["epsilon"] = rhs.epsilon;
    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::OMPLCostConvergence& rhs)
  {
    if (const YAML::Node& n = node["solutions_window"])
      rhs.solutions_window = n.as<std::size_t>();
    if (const YAML::Node& n = node["epsilon"])
      rhs.epsilon = n.as<double>();
    return true;
  }
};

//=========================== OMPLSolverConfig ===========================
template <>
struct convert<tesseract::motion_planners::OMPLSolverConfig>
{
  static Node encode(const tesseract::motion_planners::OMPLSolverConfig& rhs)
  {
    Node node;

    node["planning_time"] = rhs.planning_time;
    node["max_solutions"] = rhs.max_solutions;
    node["simplify"] = rhs.simplify;
    node["simplify_time"] = rhs.simplify_time;
    node["optimize"] = rhs.optimize;
    node["planners"] = rhs.planners;
    if (rhs.cost_threshold.has_value())
      node["cost_threshold"] = *rhs.cost_threshold;
    if (rhs.cost_convergence)
      node["cost_convergence"] = *rhs.cost_convergence;

    return node;
  }

  static bool decode(const Node& node, tesseract::motion_planners::OMPLSolverConfig& rhs)
  {
    // Check for required entries
    if (const YAML::Node& n = node["planning_time"])
      rhs.planning_time = n.as<double>();
    if (const YAML::Node& n = node["max_solutions"])
      rhs.max_solutions = n.as<int>();
    if (const YAML::Node& n = node["simplify"])
      rhs.simplify = n.as<bool>();
    if (const YAML::Node& n = node["simplify_time"])
      rhs.simplify_time = n.as<double>();
    if (const YAML::Node& n = node["optimize"])
      rhs.optimize = n.as<bool>();
    if (const YAML::Node& n = node["planners"])
      rhs.planners = n.as<std::vector<std::shared_ptr<const tesseract::motion_planners::OMPLPlannerConfigurator>>>();
    if (const YAML::Node& n = node["cost_threshold"])
      rhs.cost_threshold = n.as<double>();
    if (const YAML::Node& n = node["cost_convergence"])
      rhs.cost_convergence = n.as<tesseract::motion_planners::OMPLCostConvergence>();
    return true;
  }
};

}  // namespace YAML

#endif  // TESSERACT_MOTION_PLANNING_YAML_EXTENSIONS_H
