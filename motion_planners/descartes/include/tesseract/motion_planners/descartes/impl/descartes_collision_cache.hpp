/**
 * @file descartes_collision_cache.hpp
 * @brief The collision objects one Descartes solve shares across its waypoints and edges
 *
 * @author Jelle Feringa
 * @date December 2, 2026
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
#ifndef TESSERACT_MOTION_PLANNERS_DESCARTES_IMPL_DESCARTES_COLLISION_CACHE_HPP
#define TESSERACT_MOTION_PLANNERS_DESCARTES_IMPL_DESCARTES_COLLISION_CACHE_HPP

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <algorithm>
#include <stdexcept>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/descartes/descartes_collision_cache.h>
#include <tesseract/motion_planners/descartes/descartes_collision.h>
#include <tesseract/motion_planners/descartes/descartes_collision_edge_evaluator.h>

#include <tesseract/kinematics/joint_group.h>
#include <tesseract/environment/environment.h>

namespace tesseract::motion_planners
{
template <typename FloatType>
bool DescartesCollisionCache<FloatType>::Key::operator==(const Key& rhs) const
{
  return manipulator == rhs.manipulator && contact_manager_config == rhs.contact_manager_config &&
         collision_check_config == rhs.collision_check_config && allow_collision == rhs.allow_collision &&
         debug == rhs.debug;
}

template <typename FloatType>
DescartesCollisionCache<FloatType>::DescartesCollisionCache(
    std::shared_ptr<const tesseract::environment::Environment> env)
  : env_(std::move(env))
{
  if (env_ == nullptr)
    throw std::runtime_error("DescartesCollisionCache, environment is null");
}

template <typename FloatType>
std::shared_ptr<DescartesCollision> DescartesCollisionCache<FloatType>::getCollision(
    const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
    const tesseract::collision::ContactManagerConfig& contact_manager_config,
    const tesseract::collision::CollisionCheckConfig& collision_check_config,
    bool debug)
{
  Key key{ manip->getName(), contact_manager_config, collision_check_config, false, debug };
  auto it =
      std::find_if(collisions_.begin(), collisions_.end(), [&key](const auto& entry) { return entry.first == key; });
  if (it != collisions_.end())
    return it->second;

  auto collision =
      std::make_shared<DescartesCollision>(*env_, manip, contact_manager_config, collision_check_config, debug);
  collisions_.emplace_back(std::move(key), collision);
  return collision;
}

template <typename FloatType>
std::shared_ptr<DescartesCollisionEdgeEvaluator<FloatType>> DescartesCollisionCache<FloatType>::getEdgeEvaluator(
    const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
    const tesseract::collision::ContactManagerConfig& contact_manager_config,
    const tesseract::collision::CollisionCheckConfig& collision_check_config,
    bool allow_collision,
    bool debug)
{
  Key key{ manip->getName(), contact_manager_config, collision_check_config, allow_collision, debug };
  auto it = std::find_if(
      edge_evaluators_.begin(), edge_evaluators_.end(), [&key](const auto& entry) { return entry.first == key; });
  if (it != edge_evaluators_.end())
    return it->second;

  auto evaluator = std::make_shared<DescartesCollisionEdgeEvaluator<FloatType>>(
      *env_, manip, contact_manager_config, collision_check_config, allow_collision, debug);
  edge_evaluators_.emplace_back(std::move(key), evaluator);
  return evaluator;
}

template <typename FloatType>
std::size_t DescartesCollisionCache<FloatType>::collisionCount() const
{
  return collisions_.size();
}

template <typename FloatType>
std::size_t DescartesCollisionCache<FloatType>::edgeEvaluatorCount() const
{
  return edge_evaluators_.size();
}

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_DESCARTES_IMPL_DESCARTES_COLLISION_CACHE_HPP
