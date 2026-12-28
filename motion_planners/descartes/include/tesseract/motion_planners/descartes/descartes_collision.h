/**
 * @file descartes_collision.h
 * @brief Tesseract Descartes Collision Implementation
 *
 * @author Levi Armstrong
 * @date April 18, 2018
 *
 * @copyright Copyright (c) 2017, Southwest Research Institute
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
#ifndef TESSERACT_MOTION_PLANNERS_DESCARTES_COLLISION_H
#define TESSERACT_MOTION_PLANNERS_DESCARTES_COLLISION_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <memory>
#include <Eigen/Core>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/fwd.h>
#include <tesseract/collision/per_thread_contact_manager.h>
#include <tesseract/kinematics/fwd.h>
#include <tesseract/environment/fwd.h>

#include <tesseract/collision/types.h>

namespace tesseract::motion_planners
{
class DescartesCollision
{
public:
  using Ptr = std::shared_ptr<DescartesCollision>;
  using ConstPtr = std::shared_ptr<const DescartesCollision>;

  /**
   * @brief TesseractCollision
   * @param collision_env The collision Environment
   * @param manip The manipulator joint group
   * @param contact_manager_config Config used to set up the contact manager
   * @param collision_check_config Config used to set up collision checking
   * @param longest_valid_segment_length Used to check collisions between two state if norm(state0-state1) >
   * longest_valid_segment_length.
   * @param debug If true, this print debug information to the terminal
   */
  DescartesCollision(
      const tesseract::environment::Environment& collision_env,
      std::shared_ptr<const tesseract::kinematics::JointGroup> manip,
      const tesseract::collision::ContactManagerConfig& contact_manager_config =
          tesseract::collision::ContactManagerConfig{ 0.025 },
      tesseract::collision::CollisionCheckConfig collision_check_config = tesseract::collision::CollisionCheckConfig(),
      bool debug = false);
  virtual ~DescartesCollision() = default;

  /**
   * @brief Copy constructor that shares the per-thread contact managers, which are safe to share across threads
   * @param collision_interface Object to copy
   */
  DescartesCollision(const DescartesCollision& collision_interface);
  DescartesCollision& operator=(const DescartesCollision&) = delete;
  DescartesCollision(DescartesCollision&&) = delete;
  DescartesCollision& operator=(DescartesCollision&&) = delete;

  /**
   * @brief This check is the provided solution passes the collision test defined by this class
   * @param contact_results The collision results to populate
   * @param pos The joint values array to validate
   * @return ContactResultMap containing any contacts for the given solution
   */
  bool validate(tesseract::collision::ContactResultMap& contact_results,
                tesseract::common::LinkIdTransformMap& transforms_cache,
                const Eigen::Ref<const Eigen::VectorXd>& pos);

  /**
   * @brief This gets the distance to the closest object
   * @param contact_results The collision results to populate
   * @param pos The joint values array to calculate the distance to the closest object
   * @return The distance to the closest object
   */
  double distance(tesseract::collision::ContactResultMap& contact_results,
                  tesseract::common::LinkIdTransformMap& transforms_cache,
                  const Eigen::Ref<const Eigen::VectorXd>& pos);

  /**
   * @brief A copy of this object
   * @details Every thread already checks on its own contact manager, so the copy shares them rather than cloning.
   * @return Descartes collision interface
   */
  DescartesCollision::Ptr clone() const;

  /** @brief The number of contact managers cloned so far: one per thread that has checked with this object */
  std::size_t contactManagerCount() const;

private:
  std::shared_ptr<const tesseract::kinematics::JointGroup> manip_; /**< @brief The tesseract state solver */
  std::vector<tesseract::common::LinkId> active_link_ids_;         /**< @brief A vector of active link IDs */
  /**
   * @brief Each thread's own clone of the configured discrete contact manager
   * @details Descartes may sample waypoints from several threads at once, and a contact manager is not thread safe.
   */
  std::shared_ptr<const tesseract::collision::PerThreadDiscreteContactManager> contact_managers_;
  /** @brief The largest collision margin of the configured contact manager, the distance reported when clear */
  double max_collision_margin_{ 0 };
  tesseract::collision::CollisionCheckConfig collision_check_config_;
  bool debug_; /**< @brief Enable debug information to be printed to the terminal */
};

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_DESCARTES_COLLISION_H
