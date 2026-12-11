/**
 * @file cartesian_tolerance_archive.h
 * @brief Conversion of a Cartesian tolerance from its archived form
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
#ifndef TESSERACT_COMMAND_LANGUAGE_CARTESIAN_TOLERANCE_ARCHIVE_H
#define TESSERACT_COMMAND_LANGUAGE_CARTESIAN_TOLERANCE_ARCHIVE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <string>
#include <Eigen/Core>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract::command_language
{
/**
 * @brief Convert a Cartesian tolerance read from an archive to its fixed-size form
 * @details Archives store the tolerance as a dynamically sized vector. Archives written while the tolerance was an
 * Eigen::VectorXd hold size 0 for a waypoint without tolerance and may hold size 1, a single value the TrajOpt
 * planners applied to all six components.
 * @param tolerance The tolerance as archived: size 0 (not toleranced), 1 (one value for all six components) or 6
 * @param name The archive key it was read from, for the error message
 * @return All zeros for size 0, the value repeated six times for size 1, otherwise the six values
 * @throws InvalidCartesianToleranceSizeError if the size is not 0, 1 or 6
 */
Eigen::Matrix<double, 6, 1> cartesianToleranceFromArchive(const Eigen::VectorXd& tolerance, const std::string& name);
}  // namespace tesseract::command_language

#endif  // TESSERACT_COMMAND_LANGUAGE_CARTESIAN_TOLERANCE_ARCHIVE_H
