/**
 * @file legacy_cartesian_waypoint_archive_unit.cpp
 * @brief Loads CartesianWaypoint archives written while its tolerances were Eigen::VectorXd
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
#include <gtest/gtest.h>
#include <filesystem>
#include <functional>
#include <iostream>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/cereal_serialization.h>
#include <tesseract/command_language/invalid_cartesian_tolerance_size_error.h>
#include <tesseract/command_language/poly/cartesian_waypoint_poly.h>
#include <tesseract/command_language/poly/waypoint_poly.h>
#include <tesseract/common/serialization.h>

using namespace tesseract::command_language;
using tesseract::common::Serialization;

namespace
{
/** @brief Directory of archives written by the library while tolerances were Eigen::VectorXd */
const std::filesystem::path LEGACY_DIR = std::filesystem::path(COMMAND_LANGUAGE_TEST_DATA_DIR) / "legacy_cartesian_"
                                                                                                 "waypoint";

using Loader = std::function<WaypointPoly(const std::string&)>;

struct Format
{
  std::string extension;
  Loader load;
};

/**
 * @brief The .bin fixtures were written on an LP64 platform (8-byte long). tesseract_common's cereal Eigen
 * serialization archives an Eigen vector's rows as `long`, 4 bytes on LLP64 (Windows), so a binary archive written on
 * Linux or macOS is not readable there. XML and JSON store rows as text and are read on every platform.
 */
constexpr bool BINARY_FIXTURES_READABLE = sizeof(long) == 8;

std::vector<Format> formats()
{
  std::vector<Format> result{
    { ".xml", [](const std::string& p) { return Serialization::fromArchiveFileXML<WaypointPoly>(p); } },
    { ".json", [](const std::string& p) { return Serialization::fromArchiveFileJSON<WaypointPoly>(p); } },
  };
  if constexpr (BINARY_FIXTURES_READABLE)
    result.push_back(
        { ".bin", [](const std::string& p) { return Serialization::fromArchiveFileBinary<WaypointPoly>(p); } });
  else
    std::cout << "[   NOTE   ] .bin legacy fixtures excluded: written with an 8-byte long, this platform's long is "
              << sizeof(long) << " bytes\n";
  return result;
}

std::string archive(const std::string& stem, const Format& format)
{
  return (LEGACY_DIR / (stem + format.extension)).string();
}

/** @brief The pose every legacy archive stores */
Eigen::Isometry3d legacyPose()
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(1, 2, 3);
  return pose;
}
}  // namespace

TEST(LegacyCartesianWaypointArchive, UntolerancedLoadsAsZeroTolerance)  // NOLINT
{
  for (const Format& format : formats())
  {
    SCOPED_TRACE(format.extension);
    WaypointPoly wp;
    ASSERT_NO_THROW(wp = format.load(archive("old_untoleranced", format)));  // NOLINT
    ASSERT_TRUE(wp.isCartesianWaypoint());
    const auto& cwp = wp.as<CartesianWaypointPoly>();
    EXPECT_EQ(cwp.getName(), "untoleranced");
    EXPECT_TRUE(cwp.getTransform().isApprox(legacyPose()));
    EXPECT_FALSE(cwp.isToleranced());
    EXPECT_TRUE(cwp.getLowerTolerance().isZero(0));
    EXPECT_TRUE(cwp.getUpperTolerance().isZero(0));
  }
}

TEST(LegacyCartesianWaypointArchive, SixElementToleranceLoadsExactly)  // NOLINT
{
  Eigen::Matrix<double, 6, 1> lower;
  lower << -1, -2, -3, -4, -5, -6;
  Eigen::Matrix<double, 6, 1> upper;
  upper << 6, 5, 4, 3, 2, 1;
  for (const Format& format : formats())
  {
    SCOPED_TRACE(format.extension);
    WaypointPoly wp;
    ASSERT_NO_THROW(wp = format.load(archive("old_toleranced6", format)));  // NOLINT
    ASSERT_TRUE(wp.isCartesianWaypoint());
    const auto& cwp = wp.as<CartesianWaypointPoly>();
    EXPECT_EQ(cwp.getName(), "toleranced6");
    EXPECT_TRUE(cwp.getTransform().isApprox(legacyPose()));
    EXPECT_TRUE(cwp.isToleranced());
    EXPECT_EQ(cwp.getLowerTolerance(), lower);
    EXPECT_EQ(cwp.getUpperTolerance(), upper);
  }
}

TEST(LegacyCartesianWaypointArchive, OneElementToleranceBroadcasts)  // NOLINT
{
  // Before tolerances were fixed-size, the TrajOpt planners expanded a size-1 tolerance to all six components
  const Eigen::Matrix<double, 6, 1> lower = Eigen::Matrix<double, 6, 1>::Constant(-0.25);
  const Eigen::Matrix<double, 6, 1> upper = Eigen::Matrix<double, 6, 1>::Constant(0.5);
  for (const Format& format : formats())
  {
    SCOPED_TRACE(format.extension);
    WaypointPoly wp;
    ASSERT_NO_THROW(wp = format.load(archive("old_toleranced1", format)));  // NOLINT
    ASSERT_TRUE(wp.isCartesianWaypoint());
    const auto& cwp = wp.as<CartesianWaypointPoly>();
    EXPECT_EQ(cwp.getName(), "toleranced1");
    EXPECT_TRUE(cwp.getTransform().isApprox(legacyPose()));
    EXPECT_TRUE(cwp.isToleranced());
    EXPECT_EQ(cwp.getLowerTolerance(), lower);
    EXPECT_EQ(cwp.getUpperTolerance(), upper);
  }
}

TEST(LegacyCartesianWaypointArchive, ThreeElementToleranceThrows)  // NOLINT
{
  for (const Format& format : formats())
  {
    SCOPED_TRACE(format.extension);
    try
    {
      format.load(archive("old_toleranced3", format));
      ADD_FAILURE() << "loading a 3 element tolerance did not throw";
    }
    catch (const InvalidCartesianToleranceSizeError& e)
    {
      EXPECT_EQ(e.size(), 3);
      EXPECT_NE(std::string(e.what()).find("size 3"), std::string::npos) << e.what();
    }
    catch (const std::exception& e)
    {
      ADD_FAILURE() << "expected InvalidCartesianToleranceSizeError, got: " << e.what();
    }
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
