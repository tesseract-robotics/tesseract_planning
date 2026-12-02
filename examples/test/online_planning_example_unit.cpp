#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/examples/online_planning_example.h>
#include <filesystem>
#include <tesseract/environment/environment.h>
#include <tesseract/common/resource_locator.h>

using namespace tesseract::examples;
using namespace tesseract::common;
using namespace tesseract::environment;

TEST(TesseractExamples, OnlinePlanningDiscreteExampleUnit)  // NOLINT
{
  auto locator = std::make_shared<GeneralResourceLocator>();
  std::filesystem::path urdf_path =
      locator->locateResource("package://tesseract/support/urdf/online_planning_example.urdf")->getFilePath();
  std::filesystem::path srdf_path =
      locator->locateResource("package://tesseract/support/urdf/online_planning_example.srdf")->getFilePath();
  auto env = std::make_shared<Environment>();
  if (!env->init(urdf_path, srdf_path, locator))
    exit(1);

  OnlinePlanningExample example(env, nullptr, 12, 0.01, false, false);
  EXPECT_TRUE(example.run());
}

TEST(TesseractExamples, OnlinePlanningContinuousExampleUnit)  // NOLINT
{
  auto locator = std::make_shared<GeneralResourceLocator>();
  std::filesystem::path urdf_path =
      locator->locateResource("package://tesseract/support/urdf/online_planning_example.urdf")->getFilePath();
  std::filesystem::path srdf_path =
      locator->locateResource("package://tesseract/support/urdf/online_planning_example.srdf")->getFilePath();
  auto env = std::make_shared<Environment>();
  if (!env->init(urdf_path, srdf_path, locator))
    exit(1);

  OnlinePlanningExample example(env, nullptr, 12, 0.01, false, true);
  EXPECT_TRUE(example.run());
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
