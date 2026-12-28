/**
 * @file descartes_collision_cache.h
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
#ifndef TESSERACT_MOTION_PLANNERS_DESCARTES_COLLISION_CACHE_H
#define TESSERACT_MOTION_PLANNERS_DESCARTES_COLLISION_CACHE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <memory>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/types.h>
#include <tesseract/kinematics/fwd.h>
#include <tesseract/environment/fwd.h>

namespace tesseract::motion_planners
{
class DescartesCollision;

template <typename FloatType>
class DescartesCollisionEdgeEvaluator;

/**
 * @brief The collision objects of one Descartes solve, one per manipulator and configuration
 * @details Each collision object clones the environment's contact manager once per thread that checks with it, so
 * building one per waypoint or edge would hold one full collision world per waypoint. Within a solve the environment
 * is fixed, so waypoints and edges that check the same manipulator with the same configuration can share one object.
 * Objects are matched on the manipulator's name and on every configuration value, so two profiles with equal settings
 * share too. The cache is filled while the planner builds the samplers and evaluators, from one thread; it is not
 * thread safe. The objects it hands out are.
 *
 * The planner owns the cache for one solve and passes it to the profile by reference. A profile must not keep that
 * reference past the call it was passed to; the objects it returns are shared pointers and may be kept.
 */
template <typename FloatType>
class DescartesCollisionCache
{
public:
  /** @param env The environment of the solve, which every collision object checks against */
  explicit DescartesCollisionCache(std::shared_ptr<const tesseract::environment::Environment> env);

  /**
   * @brief The collision object for vertex checks of this manipulator and configuration, built on first request
   * @param manip The manipulator joint group
   * @param contact_manager_config Config used to set up the contact manager
   * @param collision_check_config Config used to set up collision checking
   * @param debug If true, this print debug information to the terminal
   */
  std::shared_ptr<DescartesCollision>
  getCollision(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
               const tesseract::collision::ContactManagerConfig& contact_manager_config,
               const tesseract::collision::CollisionCheckConfig& collision_check_config,
               bool debug);

  /**
   * @brief The collision edge evaluator for this manipulator and configuration, built on first request
   * @param manip The manipulator joint group
   * @param contact_manager_config Config used to set up the contact manager
   * @param collision_check_config Config used to set up collision checking
   * @param allow_collision If true, an edge in collision is valid and costed by its penetration
   * @param debug If true, this print debug information to the terminal
   */
  std::shared_ptr<DescartesCollisionEdgeEvaluator<FloatType>>
  getEdgeEvaluator(const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                   const tesseract::collision::ContactManagerConfig& contact_manager_config,
                   const tesseract::collision::CollisionCheckConfig& collision_check_config,
                   bool allow_collision,
                   bool debug);

  /** @brief The number of distinct vertex collision objects built so far */
  std::size_t collisionCount() const;

  /** @brief The number of distinct collision edge evaluators built so far */
  std::size_t edgeEvaluatorCount() const;

private:
  /**
   * @brief What makes two collision objects check the same thing
   * @details debug is part of the key so that each object keeps the debug flag it was requested with. Neither class
   * reads that flag today, so the only cost is that a debug and a normal profile do not share.
   */
  struct Key
  {
    std::string manipulator;
    tesseract::collision::ContactManagerConfig contact_manager_config;
    tesseract::collision::CollisionCheckConfig collision_check_config;
    bool allow_collision{ false };
    bool debug{ false };

    bool operator==(const Key& rhs) const;
  };

  std::shared_ptr<const tesseract::environment::Environment> env_;
  std::vector<std::pair<Key, std::shared_ptr<DescartesCollision>>> collisions_;
  std::vector<std::pair<Key, std::shared_ptr<DescartesCollisionEdgeEvaluator<FloatType>>>> edge_evaluators_;
};

using DescartesCollisionCacheF = DescartesCollisionCache<float>;
using DescartesCollisionCacheD = DescartesCollisionCache<double>;

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_DESCARTES_COLLISION_CACHE_H
