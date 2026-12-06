/**
 * @file blend_path_profile.cpp
 * @brief Profile for blending the corners of a joint-space path and for the fallback ladder of the blended path
 *
 * @author Jelle Feringa
 * @date December 5, 2026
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <yaml-cpp/yaml.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/planning/profiles/blend_path_profile.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/profile_plugin_factory.h>
#include <tesseract/common/utils.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>

namespace tesseract::task_composer
{
BlendPathProfile::BlendPathProfile() : Profile(createKey<BlendPathProfile>()) {}
BlendPathProfile::BlendPathProfile(const YAML::Node& config,
                                   const tesseract::common::ProfilePluginFactory& /*plugin_factory*/)
  : BlendPathProfile()
{
  try
  {
    if (YAML::Node n = config["radius"])
      radius = n.as<double>();
    if (YAML::Node n = config["max_step"])
      blend_options.max_step = n.as<double>();
    if (YAML::Node n = config["min_samples"])
      blend_options.min_samples = n.as<long>();
    if (YAML::Node n = config["min_corner_spacing"])
      blend_options.min_corner_spacing = n.as<double>();
    if (YAML::Node n = config["reduction_factor"])
      ladder_options.reduction_factor = n.as<double>();
    if (YAML::Node n = config["minimum_radius"])
      ladder_options.minimum_radius = n.as<double>();
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("BlendPathProfile: Failed to parse yaml config! Details: " + std::string(e.what()));
  }

  if (!(radius >= 0.0))
    throw std::runtime_error("BlendPathProfile: radius must be non-negative");
  if (!(blend_options.max_step > 0.0))
    throw std::runtime_error("BlendPathProfile: max_step must be positive");
  // Negated so that NaN is rejected too
  // NOLINTNEXTLINE(readability-simplify-boolean-expr)
  if (!(ladder_options.reduction_factor > 0.0 && ladder_options.reduction_factor < 1.0))
    throw std::runtime_error("BlendPathProfile: reduction_factor must be in (0, 1)");
  if (!(ladder_options.minimum_radius > 0.0))
    throw std::runtime_error("BlendPathProfile: minimum_radius must be positive");
}

bool BlendPathProfile::operator==(const BlendPathProfile& rhs) const
{
  using tesseract::common::almostEqualRelativeAndAbs;
  bool equal = true;
  equal &= almostEqualRelativeAndAbs(radius, rhs.radius);
  equal &= almostEqualRelativeAndAbs(blend_options.max_step, rhs.blend_options.max_step);
  equal &= (blend_options.min_samples == rhs.blend_options.min_samples);
  equal &= almostEqualRelativeAndAbs(blend_options.min_corner_spacing, rhs.blend_options.min_corner_spacing);
  equal &= almostEqualRelativeAndAbs(ladder_options.reduction_factor, rhs.ladder_options.reduction_factor);
  equal &= almostEqualRelativeAndAbs(ladder_options.minimum_radius, rhs.ladder_options.minimum_radius);
  return equal;
}

bool BlendPathProfile::operator!=(const BlendPathProfile& rhs) const { return !operator==(rhs); }

Eigen::VectorXd getBlendRadii(const tesseract::command_language::CompositeInstruction& program,
                              const tesseract::common::ProfileDictionary& profiles,
                              const std::string& ns)
{
  const auto default_profile = std::make_shared<BlendPathProfile>();
  const auto moves = program.flatten(tesseract::command_language::moveFilter);
  Eigen::VectorXd radii(static_cast<Eigen::Index>(moves.size()));
  for (std::size_t i = 0; i < moves.size(); ++i)
  {
    const auto& move = moves[i].get().as<tesseract::command_language::MoveInstructionPoly>();
    radii(static_cast<Eigen::Index>(i)) =
        profiles.getProfile<BlendPathProfile>(ns, move.getProfile(ns), default_profile)->radius;
  }
  return radii;
}

BlendPathProfile::ConstPtr getBlendCompositeProfile(const tesseract::command_language::CompositeInstruction& program,
                                                    const tesseract::common::ProfileDictionary& profiles,
                                                    const std::string& ns)
{
  return profiles.getProfile<BlendPathProfile>(ns, program.getProfile(ns), std::make_shared<BlendPathProfile>());
}

}  // namespace tesseract::task_composer
