/**
 * @file toppra_jerk_parameterization_tests.cpp
 * @brief Tests for the jerk-limited time parameterization: the spike, closed-form profiles and the limits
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
#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/toppra/jerk_sqp.h>
#include <tesseract/time_parameterization/toppra/toppra_jerk_parameterization.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization_profiles.h>
#include <tesseract/time_parameterization/toppra/cereal_serialization.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/environment/environment.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/move_instruction.h>

using namespace tesseract::time_parameterization;
using namespace tesseract::command_language;

namespace
{
/**
 * @brief The duration of the fastest rest-to-rest motion over a distance under velocity, acceleration and jerk limits
 * @details Seven segments when both the acceleration and the velocity limit are reached, fewer when not: the peak
 * velocity is found by bisection where the distance is too short to cruise.
 */
double restToRestDuration(double distance, double v, double a, double j)
{
  // The time and distance to reach a velocity from rest and return to rest, under the acceleration and jerk limits
  auto ramp_time = [&](double peak) { return peak * j >= a * a ? (peak / a) + (a / j) : 2.0 * std::sqrt(peak / j); };
  auto ramp_distance = [&](double peak) { return peak * ramp_time(peak); };

  if (ramp_distance(v) <= distance)
    return (2.0 * ramp_time(v)) + ((distance - ramp_distance(v)) / v);

  double low = 0;
  double high = v;
  for (int i = 0; i < 200; ++i)
  {
    const double middle = 0.5 * (low + high);
    (ramp_distance(middle) < distance ? low : high) = middle;
  }
  return 2.0 * ramp_time(0.5 * (low + high));
}

/** @brief The test path of the spike: q(s) = (s, 0.3 sin(2 pi s)), s in [0, 1] */
Eigen::Vector2d spikePath(double s, int order)
{
  const double w = 2.0 * M_PI;
  switch (order)
  {
    case 0:
      return { s, 0.3 * std::sin(w * s) };
    case 1:
      return { 1.0, 0.3 * w * std::cos(w * s) };
    case 2:
      return { 0.0, -0.3 * w * w * std::sin(w * s) };
    default:
      return { 0.0, -0.3 * w * w * w * std::cos(w * s) };
  }
}

/**
 * @brief The problem of the spike: 401 grid points, limits 1 rad/s, 3 rad/s^2 and, if asked, 30 rad/s^3, the slope
 * of x free at the ends
 * @param midpoints Keep the acceleration limits halfway between the grid points too, as the parameterization does
 */
JerkSqpProblem spikeProblem(bool with_jerk, JerkSqpDiscretization discretization, bool midpoints = false)
{
  constexpr int N = 400;
  JerkSqpProblem problem;
  problem.discretization = discretization;
  problem.grid = Eigen::VectorXd::LinSpaced(N + 1, 0.0, 1.0);
  problem.upper = Eigen::VectorXd::Constant(N + 1, std::numeric_limits<double>::infinity());
  for (int site = 0; site <= (midpoints ? 2 * N : N); ++site)
  {
    const double s = midpoints ? site / (2.0 * N) : static_cast<double>(site) / N;
    const Eigen::Vector2d q1 = spikePath(s, 1);
    const Eigen::Vector2d q2 = spikePath(s, 2);
    const Eigen::Vector2d q3 = spikePath(s, 3);
    for (Eigen::Index i = 0; i < 2; ++i)
    {
      if (q1[i] != 0.0)
      {
        const double bound = std::pow(1.0 / q1[i], 2);
        if (!midpoints || site % 2 == 0)
        {
          const auto k = static_cast<Eigen::Index>(midpoints ? site / 2 : site);
          problem.upper[k] = std::min(problem.upper[k], bound);
        }
      }
      problem.linear.push_back({ s, q2[i], 0.5 * q1[i], 0.0, -3.0, 3.0 });
      if (with_jerk && (!midpoints || site % 2 == 0))
      {
        problem.jerk.push_back({ s, q3[i], 1.5 * q2[i], 0.5 * q1[i], 30.0 });
        problem.jerk.push_back({ s, -q3[i], -1.5 * q2[i], -0.5 * q1[i], 30.0 });
      }
    }
  }
  return problem;
}

/** @brief The largest |joint jerk| / 30 at the grid points of the spike problem, with the true jerk */
double spikeJerkRatio(const JerkSqpResult& result)
{
  double ratio = 0;
  for (Eigen::Index k = 0; k < result.values.size(); ++k)
  {
    const double s = static_cast<double>(k) / 400.0;
    const double x = result.evaluate(s, 0);
    const Eigen::Vector2d jerk =
        std::sqrt(x) * ((spikePath(s, 3) * x) + (1.5 * spikePath(s, 2) * result.evaluate(s, 1)) +
                        (0.5 * spikePath(s, 1) * result.evaluate(s, 2)));
    ratio = std::max(ratio, jerk.cwiseAbs().maxCoeff() / 30.0);
  }
  return ratio;
}
}  // namespace

TEST(JerkSqpUnit, reproducesSpike)  // NOLINT
{
  // The discretization of the spike: finite differences on the grid
  const auto fd = JerkSqpDiscretization::FINITE_DIFFERENCES;
  const Eigen::VectorXd crawl = Eigen::VectorXd::Constant(401, 1e-3);
  JerkSqpSettings settings;
  settings.max_rounds = 60;
  settings.eps_abs = 1e-9;  // the tolerances of the spike
  settings.eps_rel = 1e-10;

  // A: acceleration-limited, cold start from a crawl, which is feasible
  settings.start_is_feasible = true;
  const JerkSqpResult acceleration = solveJerkSqp(spikeProblem(false, fd), crawl, settings);
  ASSERT_TRUE(acceleration.success) << acceleration.message;

  // B: jerk-limited, cold start from a crawl
  const JerkSqpResult cold = solveJerkSqp(spikeProblem(true, fd), crawl, settings);
  ASSERT_TRUE(cold.success) << cold.message;

  // C: jerk-limited, warm start from A, which violates the jerk limit
  settings.start_is_feasible = false;
  const JerkSqpResult warm = solveJerkSqp(spikeProblem(true, fd), acceleration.values, settings);
  ASSERT_TRUE(warm.success) << warm.message;

  std::cout << "acceleration-limited " << acceleration.duration << " in " << acceleration.rounds << " rounds\n"
            << "jerk-limited, cold   " << cold.duration << " in " << cold.rounds << " rounds\n"
            << "jerk-limited, warm   " << warm.duration << " in " << warm.rounds << " rounds\n"
            << "jerk of A            " << spikeJerkRatio(acceleration) << " x the limit\n"
            << "jerk of C            " << spikeJerkRatio(warm) << " x the limit\n";

  // The spike reports its durations to four decimals, and takes 13, 14 and 3 rounds
  EXPECT_NEAR(acceleration.duration, 2.1879, 5e-5);
  EXPECT_NEAR(cold.duration, 2.2113, 5e-5);
  EXPECT_NEAR(warm.duration, 2.2113, 5e-5);
  EXPECT_NEAR(warm.history[1], 2.2117, 5e-5);
  EXPECT_EQ(acceleration.rounds, 13);
  EXPECT_EQ(cold.rounds, 14);
  EXPECT_EQ(warm.rounds, 3);
  EXPECT_GT(spikeJerkRatio(acceleration), 10.0);
  EXPECT_LE(spikeJerkRatio(warm), 1.0 + 1e-6);
  EXPECT_LE(spikeJerkRatio(cold), 1.0 + 1e-6);

  // Every iterate after the first is feasible, so the duration only decreases
  for (std::size_t i = 2; i < cold.history.size(); ++i)
    EXPECT_LE(cold.history[i], cold.history[i - 1] + 1e-12);
  for (std::size_t i = 2; i < warm.history.size(); ++i)
    EXPECT_LE(warm.history[i], warm.history[i - 1] + 1e-12);
}

TEST(JerkSqpUnit, bSplineAgreesWithSpike)  // NOLINT
{
  // The acceleration-limited start of the spike, by finite differences
  JerkSqpSettings settings;
  settings.max_rounds = 60;
  settings.start_is_feasible = true;
  const JerkSqpResult acceleration = solveJerkSqp(
      spikeProblem(false, JerkSqpDiscretization::FINITE_DIFFERENCES), Eigen::VectorXd::Constant(401, 1e-3), settings);
  ASSERT_TRUE(acceleration.success) << acceleration.message;

  // The jerk-limited problem with x a cubic B-spline, the acceleration limits kept halfway between the grid points too
  settings.start_is_feasible = false;
  const JerkSqpResult warm =
      solveJerkSqp(spikeProblem(true, JerkSqpDiscretization::CUBIC_B_SPLINE, true), acceleration.values, settings);
  ASSERT_TRUE(warm.success) << warm.message;
  std::cout << "B-spline, jerk-limited, warm " << warm.duration << " in " << warm.rounds << " rounds, jerk "
            << spikeJerkRatio(warm) << " x the limit\n";

  // A different discretization of the same continuous problem: close, not equal
  EXPECT_NEAR(warm.duration, 2.2113, 1e-3 * 2.2113);
  EXPECT_LE(warm.rounds, 5);
  EXPECT_LE(spikeJerkRatio(warm), 1.0 + 1e-6);
}

TEST(JerkSqpUnit, reportsInfeasibleProblem)  // NOLINT
{
  // x must reach 10 one grid step after the start, at a bounded path acceleration: impossible
  JerkSqpProblem problem = spikeProblem(true, JerkSqpDiscretization::CUBIC_B_SPLINE);
  problem.linear.push_back({ 1.0 / 400.0, 1.0, 0.0, 0.0, 10.0, std::numeric_limits<double>::infinity() });
  const JerkSqpResult result = solveJerkSqp(problem, Eigen::VectorXd::Constant(401, 1e-3), JerkSqpSettings());
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("PIQP"), std::string::npos) << result.message;
}

class ToppraJerkParameterizationUnit : public ::testing::Test
{
protected:
  std::string name_{ "ToppraJerkParameterizationUnit" };
  tesseract::common::GeneralResourceLocator::Ptr locator_;
  tesseract::environment::Environment::Ptr env_;
  tesseract::common::ManipulatorInfo manip_;
  mutable ToppraParameterizationReport report_;
  std::vector<tesseract::common::JointId> joint_ids_{
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"
  };

  void SetUp() override
  {
    locator_ = std::make_shared<tesseract::common::GeneralResourceLocator>();
    auto env = std::make_shared<tesseract::environment::Environment>();
    std::filesystem::path urdf_path(
        locator_->locateResource("package://tesseract/support/urdf/abb_irb2400.urdf")->getFilePath());
    std::filesystem::path srdf_path(
        locator_->locateResource("package://tesseract/support/urdf/abb_irb2400.srdf")->getFilePath());
    EXPECT_TRUE(env->init(urdf_path, srdf_path, locator_));
    env_ = env;

    manip_.manipulator = "manipulator";
    manip_.working_frame = "base_link";
    manip_.tcp_frame = "tool0";
  }

  /** @brief A program of equally spaced waypoints on the straight joint-space segment between two positions */
  CompositeInstruction createProgram(const Eigen::VectorXd& start, const Eigen::VectorXd& goal, int steps) const
  {
    CompositeInstruction program;
    program.setManipulatorInfo(manip_);
    for (int i = 0; i <= steps; ++i)
      program.push_back(MoveInstruction(StateWaypoint{ joint_ids_, start + ((goal - start) * i / steps) },
                                        MoveInstructionType::FREESPACE,
                                        "profile_name"));
    return program;
  }

  /** @brief The path of the spike on the first two joints, sampled at the given number of intervals */
  CompositeInstruction createSpikeProgram(int intervals) const
  {
    CompositeInstruction program;
    program.setManipulatorInfo(manip_);
    for (int i = 0; i <= intervals; ++i)
    {
      Eigen::VectorXd position = Eigen::VectorXd::Zero(6);
      position.head<2>() = spikePath(static_cast<double>(i) / intervals, 0);
      program.push_back(
          MoveInstruction(StateWaypoint{ joint_ids_, position }, MoveInstructionType::FREESPACE, "profile_name"));
    }
    return program;
  }

  /** @brief A profile with the same velocity, acceleration and jerk limit for every joint */
  static std::shared_ptr<ToppraCompositeProfile> createProfile(double v, double a, double j)
  {
    auto profile = std::make_shared<ToppraCompositeProfile>();
    profile->override_limits = true;
    auto symmetric = [](double limit) {
      Eigen::MatrixX2d limits(6, 2);
      limits.col(0).setConstant(-limit);
      limits.col(1).setConstant(limit);
      return limits;
    };
    profile->velocity_limits = symmetric(v);
    profile->acceleration_limits = symmetric(a);
    profile->jerk_limits = symmetric(j);
    return profile;
  }

  bool computeJerk(CompositeInstruction& program, const std::shared_ptr<ToppraCompositeProfile>& profile) const
  {
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
    ToppraJerkParameterization solver(name_);
    report_ = solver.computeWithReport(program, *env_, profiles);
    if (report_.success && !profile->allow_best_effort)
      EXPECT_LE(report_.worst_limit_ratio, 1.0 + profile->limit_tolerance);
    return report_.success;
  }

  bool computeToppra(CompositeInstruction& program, const std::shared_ptr<ToppraCompositeProfile>& profile) const
  {
    tesseract::common::ProfileDictionary profiles;
    profiles.addProfile(name_, DEFAULT_PROFILE_KEY, profile);
    ToppraParameterization solver(name_);
    return solver.computeWithReport(program, *env_, profiles).success;
  }

  static double duration(CompositeInstruction& program)
  {
    auto flattened = program.flatten(moveFilter);
    const InstructionsTrajectory trajectory(flattened);
    return trajectory.getTimeFromStart(trajectory.size() - 1);
  }

  /** @brief The largest |joint jerk| by finite differences of the written accelerations and times */
  static double finiteDifferenceJerk(CompositeInstruction& program)
  {
    auto flattened = program.flatten(moveFilter);
    const InstructionsTrajectory trajectory(flattened);
    double jerk = 0;
    for (Eigen::Index i = 0; i + 1 < trajectory.size(); ++i)
    {
      const double dt = trajectory.getTimeFromStart(i + 1) - trajectory.getTimeFromStart(i);
      jerk = std::max(jerk,
                      ((trajectory.getAcceleration(i + 1) - trajectory.getAcceleration(i)) / dt).cwiseAbs().maxCoeff());
    }
    return jerk;
  }

  /** @brief The largest |joint velocity| and |joint acceleration| written */
  static std::pair<double, double> maxVelocityAndAcceleration(CompositeInstruction& program)
  {
    auto flattened = program.flatten(moveFilter);
    const InstructionsTrajectory trajectory(flattened);
    double velocity = 0;
    double acceleration = 0;
    for (Eigen::Index i = 0; i < trajectory.size(); ++i)
    {
      velocity = std::max(velocity, trajectory.getVelocity(i).cwiseAbs().maxCoeff());
      acceleration = std::max(acceleration, trajectory.getAcceleration(i).cwiseAbs().maxCoeff());
    }
    return { velocity, acceleration };
  }
};

TEST_F(ToppraJerkParameterizationUnit, profileSerialization)  // NOLINT
{
  auto profile = createProfile(1.0, 2.0, 20.0);
  profile->max_jerk_scaling_factor = 0.5;
  profile->jerk_binding_ratio = 400.0;
  profile->max_sqp_rounds = 12;
  tesseract::common::testSerializationDerivedClass<tesseract::common::Profile, ToppraCompositeProfile>(profile,
                                                                                                       "ToppraJerkPr"
                                                                                                       "ofile");
  auto other = createProfile(1.0, 2.0, 20.0);
  EXPECT_NE(*profile, *other);
  other->max_jerk_scaling_factor = 0.5;
  other->jerk_binding_ratio = 400.0;
  other->max_sqp_rounds = 12;
  EXPECT_EQ(*profile, *other);
  other->jerk_limits(0, 1) = 21.0;
  EXPECT_NE(*profile, *other);
}

TEST_F(ToppraJerkParameterizationUnit, singleJointMatchesSevenSegments)  // NOLINT
{
  // Long enough to reach both the acceleration and the velocity limit
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  goal[0] = 2.0;
  CompositeInstruction program = createProgram(Eigen::VectorXd::Zero(6), goal, 200);
  ASSERT_TRUE(computeJerk(program, createProfile(1.0, 1.0, 5.0)));
  EXPECT_TRUE(report_.jerk_limited);

  const double expected = restToRestDuration(2.0, 1.0, 1.0, 5.0);
  std::cout << "seven segments: " << duration(program) << " s, closed form " << expected << " s, " << report_.sqp_rounds
            << " rounds\n";
  EXPECT_NEAR(duration(program), expected, 5e-3 * expected);
  EXPECT_LE(finiteDifferenceJerk(program), 5.0 * (1.0 + 1e-2));
  const auto [velocity, acceleration] = maxVelocityAndAcceleration(program);
  EXPECT_LE(velocity, 1.0 + 1e-3);
  EXPECT_LE(acceleration, 1.0 + 1e-3);
  EXPECT_GT(velocity, 0.999);
  EXPECT_GT(acceleration, 0.99);

  auto flattened = program.flatten(moveFilter);
  const InstructionsTrajectory trajectory(flattened);
  EXPECT_TRUE(trajectory.isTimeStrictlyIncreasing());
  EXPECT_NEAR(trajectory.getVelocity(0).norm(), 0, 1e-12);
  EXPECT_NEAR(trajectory.getVelocity(trajectory.size() - 1).norm(), 0, 1e-12);
}

TEST_F(ToppraJerkParameterizationUnit, singleJointMatchesFourSegments)  // NOLINT
{
  // Too short to reach either limit: the jerk alone shapes the motion
  Eigen::VectorXd goal = Eigen::VectorXd::Zero(6);
  goal[1] = 0.2;
  CompositeInstruction program = createProgram(Eigen::VectorXd::Zero(6), goal, 100);
  ASSERT_TRUE(computeJerk(program, createProfile(1.0, 1.0, 1.0)));

  const double expected = restToRestDuration(0.2, 1.0, 1.0, 1.0);
  std::cout << "four segments: " << duration(program) << " s, closed form " << expected << " s, " << report_.sqp_rounds
            << " rounds\n";
  EXPECT_NEAR(duration(program), expected, 5e-3 * expected);
  EXPECT_LE(finiteDifferenceJerk(program), 1.0 * (1.0 + 1e-2));
  const auto [velocity, acceleration] = maxVelocityAndAcceleration(program);
  EXPECT_LT(velocity, 0.5);
  EXPECT_LT(acceleration, 0.9);
}

TEST_F(ToppraJerkParameterizationUnit, curvedPathKeepsJerkLimit)  // NOLINT
{
  // The path of the spike, on a robot
  CompositeInstruction program = createSpikeProgram(400);
  auto profile = createProfile(1.0, 3.0, 30.0);
  profile->verification_samples = 9;  // the limits are checked at ten times the grid
  ASSERT_TRUE(computeJerk(program, profile));
  EXPECT_TRUE(report_.jerk_limited);
  const double jerk_limited = duration(program);

  CompositeInstruction reference = createSpikeProgram(400);
  ASSERT_TRUE(computeToppra(reference, profile));
  const double acceleration_limited = duration(reference);

  std::cout << "spike path: acceleration-limited " << acceleration_limited << " s, jerk-limited " << jerk_limited
            << " s, " << report_.sqp_rounds << " rounds, " << report_.tightening_rounds << " tightening, worst "
            << report_.worst_limit << " " << report_.worst_limit_ratio << ", jerk by differences "
            << finiteDifferenceJerk(program) << " (toppra " << finiteDifferenceJerk(reference) << ")\n";

  EXPECT_GT(jerk_limited, acceleration_limited);
  EXPECT_LE(finiteDifferenceJerk(program), 30.0 * (1.0 + 1e-2));
  EXPECT_GT(finiteDifferenceJerk(reference), 10.0 * 30.0);
  const auto [velocity, acceleration] = maxVelocityAndAcceleration(program);
  EXPECT_LE(velocity, 1.0 + 1e-3);
  EXPECT_LE(acceleration, 3.0 * (1.0 + 1e-3));
}

TEST_F(ToppraJerkParameterizationUnit, inactiveJerkLimitGivesAccelerationLimitedMotion)  // NOLINT
{
  CompositeInstruction reference = createSpikeProgram(400);
  ASSERT_TRUE(computeToppra(reference, createProfile(1.0, 3.0, 30.0)));

  // At the binding ratio jerk is not limited
  CompositeInstruction high = createSpikeProgram(400);
  ASSERT_TRUE(computeJerk(high, createProfile(1.0, 3.0, 3.0 * 800.0)));
  EXPECT_FALSE(report_.jerk_limited);
  EXPECT_EQ(report_.sqp_rounds, 0);
  EXPECT_NEAR(duration(high), duration(reference), 1e-12);

  // Nor without jerk limits
  CompositeInstruction none = createSpikeProgram(400);
  ASSERT_TRUE(computeJerk(none, createProfile(1.0, 3.0, std::numeric_limits<double>::infinity())));
  EXPECT_FALSE(report_.jerk_limited);
  EXPECT_NEAR(duration(none), duration(reference), 1e-12);
}

TEST_F(ToppraJerkParameterizationUnit, convergesToAccelerationLimitedAsJerkGrows)  // NOLINT
{
  CompositeInstruction reference = createSpikeProgram(400);
  ASSERT_TRUE(computeToppra(reference, createProfile(1.0, 3.0, 30.0)));
  const double acceleration_limited = duration(reference);

  double previous = std::numeric_limits<double>::infinity();
  for (const double ratio : { 10.0, 50.0, 200.0, 700.0 })
  {
    CompositeInstruction program = createSpikeProgram(400);
    ASSERT_TRUE(computeJerk(program, createProfile(1.0, 3.0, 3.0 * ratio))) << ratio;
    EXPECT_TRUE(report_.jerk_limited);
    const double jerk_limited = duration(program);
    std::cout << "jerk/acceleration " << ratio << ": " << jerk_limited << " s (acceleration-limited "
              << acceleration_limited << " s), " << report_.sqp_rounds << " rounds\n";
    EXPECT_LT(jerk_limited, previous);
    previous = jerk_limited;
  }
  EXPECT_NEAR(previous, acceleration_limited, 1e-2 * acceleration_limited);
}

TEST_F(ToppraJerkParameterizationUnit, invalidJerkLimitsFail)  // NOLINT
{
  CompositeInstruction program = createSpikeProgram(100);
  auto profile = createProfile(1.0, 3.0, 30.0);
  profile->jerk_limits(1, 0) = 5.0;  // a lower limit above zero
  EXPECT_FALSE(computeJerk(program, profile));
  EXPECT_FALSE(report_.success);

  profile = createProfile(1.0, 3.0, 30.0);
  profile->jerk_limits = Eigen::MatrixX2d(5, 2);  // a row short
  EXPECT_FALSE(computeJerk(program, profile));
}

TEST_F(ToppraJerkParameterizationUnit, unmetLimitsFailUnlessBestEffort)  // NOLINT
{
  // No tightening and no tolerance: the limits between grid points are not met exactly on a coarse grid
  CompositeInstruction program = createSpikeProgram(100);
  auto profile = createProfile(1.0, 3.0, 30.0);
  profile->max_grid_step = 0.05;
  profile->limit_tolerance = 0.0;
  profile->verification_samples = 9;
  profile->max_tightening_rounds = 0;
  EXPECT_FALSE(computeJerk(program, profile));
  EXPECT_GT(report_.worst_limit_ratio, 1.0);

  profile->allow_best_effort = true;
  program = createSpikeProgram(100);
  EXPECT_TRUE(computeJerk(program, profile));
  EXPECT_GT(report_.worst_limit_ratio, 1.0);
}

TEST_F(ToppraJerkParameterizationUnit, timing)  // NOLINT
{
  for (const int intervals : { 25, 100, 400, 1600 })
  {
    auto profile = createProfile(1.0, 3.0, 30.0);
    CompositeInstruction toppra_program = createSpikeProgram(intervals);
    auto begin = std::chrono::steady_clock::now();
    ASSERT_TRUE(computeToppra(toppra_program, profile));
    const double toppra_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();

    CompositeInstruction jerk_program = createSpikeProgram(intervals);
    begin = std::chrono::steady_clock::now();
    ASSERT_TRUE(computeJerk(jerk_program, profile));
    const double jerk_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();

    std::cout << intervals + 1 << " waypoints: toppra " << toppra_ms << " ms, jerk-limited " << jerk_ms << " ms ("
              << report_.sqp_rounds << " rounds, " << report_.solver_iterations << " solver iterations, "
              << report_.tightening_rounds << " tightening), durations " << duration(toppra_program) << " / "
              << duration(jerk_program) << " s\n";
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
