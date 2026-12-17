/**
 * @file invalid_cartesian_tolerance_size_error.h
 * @brief Thrown when an archived Cartesian tolerance has a size other than 0, 1 or 6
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
#ifndef TESSERACT_COMMAND_LANGUAGE_INVALID_CARTESIAN_TOLERANCE_SIZE_ERROR_H
#define TESSERACT_COMMAND_LANGUAGE_INVALID_CARTESIAN_TOLERANCE_SIZE_ERROR_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <stdexcept>
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract::command_language
{
/**
 * @brief A Cartesian tolerance read from an archive has a size other than 0 (not toleranced), 1 (one value for all six
 * components) or 6 ([x, y, z, rx, ry, rz])
 */
class InvalidCartesianToleranceSizeError : public std::runtime_error
{
public:
  /**
   * @param name The tolerance that has the invalid size, e.g. "upper_tolerance"
   * @param size The size it has
   */
  InvalidCartesianToleranceSizeError(const std::string& name, long size)
    : std::runtime_error("CartesianWaypoint: " + name + " has size " + std::to_string(size) +
                         ", but only size 0 (not toleranced), 1 (one value for all six components) or 6 ([x, y, z, rx, "
                         "ry, rz]) is valid")
    , size_(size)
  {
  }

  /** @brief The invalid size */
  long size() const { return size_; }

private:
  long size_;
};
}  // namespace tesseract::command_language

#endif  // TESSERACT_COMMAND_LANGUAGE_INVALID_CARTESIAN_TOLERANCE_SIZE_ERROR_H
