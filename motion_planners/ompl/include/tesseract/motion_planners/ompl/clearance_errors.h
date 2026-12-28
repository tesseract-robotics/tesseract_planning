/**
 * @file clearance_errors.h
 * @brief The two ways an OMPLRealVectorMoveProfile::clearance_distance is refused
 *
 * @date November 9, 2026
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
#ifndef TESSERACT_MOTION_PLANNERS_OMPL_CLEARANCE_ERRORS_H
#define TESSERACT_MOTION_PLANNERS_OMPL_CLEARANCE_ERRORS_H

#include <stdexcept>

namespace tesseract::motion_planners
{
/**
 * @brief A clearance_distance is negative or not finite
 * @details Derives from std::invalid_argument, so existing catch sites keep working.
 */
class ClearanceDistanceOutOfRangeError : public std::invalid_argument
{
public:
  using std::invalid_argument::invalid_argument;
};

/**
 * @brief A clearance_distance > 0 was requested with a collision check type other than DISCRETE or LVS_DISCRETE
 * @details With any other type no StateCollisionValidator computes clearance. Derives from std::invalid_argument, so
 * existing catch sites keep working.
 */
class ClearanceCollisionTypeError : public std::invalid_argument
{
public:
  using std::invalid_argument::invalid_argument;
};
}  // namespace tesseract::motion_planners

#endif  // TESSERACT_MOTION_PLANNERS_OMPL_CLEARANCE_ERRORS_H
