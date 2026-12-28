/**
 * @file contact_check_program_errors.h
 * @brief Errors raised when a program cannot be flattened into a single joint trajectory for contact checking.
 *
 * @copyright Copyright (c) 2026, Southwest Research Institute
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
#ifndef TESSERACT_MOTION_PLANNERS_CONTACT_CHECK_PROGRAM_ERRORS_H
#define TESSERACT_MOTION_PLANNERS_CONTACT_CHECK_PROGRAM_ERRORS_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/types.h>

namespace tesseract::motion_planners
{
namespace detail
{
/** @brief Format joint ids as "[a, b, c]" for error messages */
inline std::string formatJointIds(const std::vector<tesseract::common::JointId>& ids)
{
  std::string s = "[";
  for (std::size_t i = 0; i < ids.size(); ++i)
  {
    if (i > 0)
      s += ", ";
    s += ids[i].name();
  }
  return s + "]";
}
}  // namespace detail

/**
 * @brief A waypoint's joint ids are not the same set as the program's first waypoint.
 *
 * contactCheckProgram checks the program as one joint trajectory, so every waypoint must name the same joints. The
 * order may differ; the waypoint's values are then reordered to the first waypoint's order.
 */
class InconsistentJointIdsError : public std::runtime_error
{
public:
  /**
   * @param waypoint_index Index of the offending waypoint among the program's move instructions
   * @param expected Joint ids of the program's first waypoint
   * @param found Joint ids of the offending waypoint
   */
  InconsistentJointIdsError(std::size_t waypoint_index,
                            const std::vector<tesseract::common::JointId>& expected,
                            const std::vector<tesseract::common::JointId>& found)
    : std::runtime_error("contactCheckProgram: waypoint " + std::to_string(waypoint_index) + " has joint ids " +
                         detail::formatJointIds(found) + " but the program's first waypoint has " +
                         detail::formatJointIds(expected) + "; every waypoint must name the same set of joints")
    , waypoint_index_(waypoint_index)
  {
  }

  /** @brief Index of the offending waypoint among the program's move instructions */
  std::size_t waypointIndex() const noexcept { return waypoint_index_; }

private:
  std::size_t waypoint_index_;
};

/**
 * @brief A waypoint names the same joint more than once.
 *
 * Each joint id is one column of the trajectory contactCheckProgram checks, so a repeated id has no single column for
 * its values.
 */
class DuplicateJointIdsError : public std::runtime_error
{
public:
  /**
   * @param waypoint_index Index of the offending waypoint among the program's move instructions
   * @param ids Joint ids of the offending waypoint
   * @param duplicate The first joint id that appears more than once
   */
  DuplicateJointIdsError(std::size_t waypoint_index,
                         const std::vector<tesseract::common::JointId>& ids,
                         const tesseract::common::JointId& duplicate)
    : std::runtime_error("contactCheckProgram: waypoint " + std::to_string(waypoint_index) + " has joint ids " +
                         detail::formatJointIds(ids) + " naming " + duplicate.name() + " more than once")
    , waypoint_index_(waypoint_index)
  {
  }

  /** @brief Index of the offending waypoint among the program's move instructions */
  std::size_t waypointIndex() const noexcept { return waypoint_index_; }

private:
  std::size_t waypoint_index_;
};

/**
 * @brief A waypoint's joint position vector does not have one value per joint id.
 */
class JointPositionSizeError : public std::runtime_error
{
public:
  /**
   * @param waypoint_index Index of the offending waypoint among the program's move instructions
   * @param num_joint_ids Number of joint ids the waypoint names
   * @param num_positions Number of joint values the waypoint holds
   */
  JointPositionSizeError(std::size_t waypoint_index, std::size_t num_joint_ids, std::size_t num_positions)
    : std::runtime_error("contactCheckProgram: waypoint " + std::to_string(waypoint_index) + " names " +
                         std::to_string(num_joint_ids) + " joints but holds " + std::to_string(num_positions) +
                         " joint values")
    , waypoint_index_(waypoint_index)
  {
  }

  /** @brief Index of the offending waypoint among the program's move instructions */
  std::size_t waypointIndex() const noexcept { return waypoint_index_; }

private:
  std::size_t waypoint_index_;
};

}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_CONTACT_CHECK_PROGRAM_ERRORS_H
