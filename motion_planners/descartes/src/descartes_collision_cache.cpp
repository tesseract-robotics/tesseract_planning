/**
 * @file descartes_collision_cache.cpp
 * @brief The collision objects one Descartes solve shares across its waypoints and edges
 *
 * @author Levi Armstrong
 * @author Jelle Feringa
 * @date April 18, 2018
 *
 * @copyright Copyright (c) 2017, Southwest Research Institute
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
#include <tesseract/motion_planners/descartes/impl/descartes_collision_cache.hpp>

namespace tesseract::motion_planners
{
// Explicit template instantiation
template class DescartesCollisionCache<float>;
template class DescartesCollisionCache<double>;

}  // namespace tesseract::motion_planners
