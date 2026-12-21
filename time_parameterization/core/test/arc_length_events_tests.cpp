/**
 * @file arc_length_events_tests.cpp
 * @brief Tests for events resolved from the TCP arc length against closed-form motions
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
#include <cmath>
#include <filesystem>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/arc_length_events.h>

#include <tesseract/common/resource_locator.h>
#include <tesseract/environment/environment.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/move_instruction.h>

using namespace tesseract::time_parameterization;
using namespace tesseract::command_language;

namespace
{
/** @brief The rotation of joint 1 and its first two derivatives at a time */
struct Rotation
{
  std::function<double(double)> angle;
  std::function<double(double)> rate;
  std::function<double(double)> acceleration;
};

/** @brief Equally spaced times from start to end, both included */
std::vector<double> linspace(double start, double end, int intervals)
{
  std::vector<double> times;
  for (int i = 0; i <= intervals; ++i)
    times.push_back(start + ((end - start) * i / intervals));
  return times;
}

constexpr double TIME_TOLERANCE = 1e-9;
}  // namespace

class ArcLengthEventsUnit : public ::testing::Test
{
protected:
  tesseract::common::GeneralResourceLocator::Ptr locator_;
  tesseract::environment::Environment::Ptr env_;
  tesseract::common::ManipulatorInfo manip_;
  std::vector<tesseract::common::JointId> joint_ids_{
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"
  };
  /** @brief The configuration the rotation of joint 1 starts from */
  Eigen::VectorXd start_{ Eigen::VectorXd(6) };
  /** @brief The distance of the TCP from the axis of joint 1 */
  double radius_{ 0 };

  void SetUp() override
  {
    locator_ = std::make_shared<tesseract::common::GeneralResourceLocator>();
    auto env = std::make_shared<tesseract::environment::Environment>();

    std::filesystem::path urdf_path(
        locator_->locateResource("package://tesseract/support/urdf/abb_irb2400.urdf")->getFilePath());
    std::filesystem::path srdf_path(
        locator_->locateResource("package://tesseract/support/urdf/abb_irb2400.srdf")->getFilePath());
    ASSERT_TRUE(env->init(urdf_path, srdf_path, locator_));
    env_ = env;

    manip_.manipulator = "manipulator";
    manip_.working_frame = "base_link";
    manip_.tcp_frame = "tool0";

    start_ << 0.0, 0.3, 0.2, 0.4, 0.5, 0.6;
    // Joint 1 turns about the z axis of the base link through its origin, so the TCP moves on a horizontal circle
    const Eigen::Vector3d tcp = env_->getJointGroup("manipulator")->calcFwdKin(start_).at("tool0").translation();
    radius_ = tcp.head<2>().norm();
    ASSERT_GT(radius_, 0.5);
  }

  /**
   * @brief A program of one segment per time grid, joint 1 turning as given from the start configuration
   * @param segments The times of the waypoints of each segment; the first waypoint of each segment after the first is
   * the last waypoint of the previous one, and is not repeated
   * @param velocities Store the joint velocities
   * @param accelerations Store the joint accelerations
   */
  CompositeInstruction createProgram(const Rotation& rotation,
                                     const std::vector<std::vector<double>>& segments,
                                     bool velocities = true,
                                     bool accelerations = true) const
  {
    CompositeInstruction program;
    program.setManipulatorInfo(manip_);
    for (std::size_t s = 0; s < segments.size(); ++s)
    {
      CompositeInstruction segment;
      for (std::size_t i = (s == 0) ? 0 : 1; i < segments[s].size(); ++i)
      {
        const double t = segments[s][i];
        Eigen::VectorXd position = start_;
        position[0] += rotation.angle(t);
        StateWaypoint waypoint(joint_ids_, position);
        if (velocities)
        {
          Eigen::VectorXd velocity = Eigen::VectorXd::Zero(6);
          velocity[0] = rotation.rate(t);
          waypoint.setVelocity(velocity);
        }
        if (accelerations)
        {
          Eigen::VectorXd acceleration = Eigen::VectorXd::Zero(6);
          acceleration[0] = rotation.acceleration(t);
          waypoint.setAcceleration(acceleration);
        }
        waypoint.setTime(t);
        segment.push_back(MoveInstruction(waypoint, MoveInstructionType::FREESPACE, "profile_name"));
      }
      program.push_back(segment);
    }
    return program;
  }

  /** @brief An event at a position from the anchor of a segment */
  static TrajectoryEvent event(std::size_t segment,
                               TrajectoryEventAnchor anchor,
                               double position,
                               double time_offset = 0.0,
                               TrajectoryEventPositionType type = TrajectoryEventPositionType::ARC_LENGTH)
  {
    TrajectoryEvent e;
    e.segment = segment;
    e.anchor = anchor;
    e.position = position;
    e.time_offset = time_offset;
    e.position_type = type;
    e.payload = std::string("payload ") + std::to_string(segment);
    return e;
  }
};

/** @brief At constant joint rate the TCP moves at constant speed r w: an event at arc length d is at d / (r w) */
TEST_F(ArcLengthEventsUnit, ConstantRateCircle)  // NOLINT
{
  const double rate = 0.5;
  const Rotation rotation{ [=](double t) { return rate * t; },
                           [=](double) { return rate; },
                           [](double) { return 0.0; } };
  CompositeInstruction program =
      createProgram(rotation, { linspace(0.0, 1.0, 7), linspace(1.0, 2.0, 5), linspace(2.0, 3.0, 9) });

  const TcpArcLength arc_length(program, *env_);
  const double speed = radius_ * rate;
  ASSERT_EQ(arc_length.numSegments(), 3U);
  EXPECT_NEAR(arc_length.length(), speed * 3.0, 1e-12);
  EXPECT_NEAR(arc_length.segmentArcLengths(1)[0], speed * 1.0, 1e-12);
  EXPECT_NEAR(arc_length.segmentArcLengths(1)[1], speed * 2.0, 1e-12);
  EXPECT_NEAR(arc_length.segmentTimes(2)[0], 2.0, 1e-15);
  for (double t : { 0.0, 0.123, 1.0, 1.7, 2.999, 3.0 })
  {
    EXPECT_NEAR(arc_length.arcLength(t), speed * t, 1e-12);
    EXPECT_NEAR(arc_length.time(speed * t), t, TIME_TOLERANCE);
    // The interpolated TCP stays on the circle
    EXPECT_NEAR(arc_length.tcpPosition(t).head<2>().norm(), radius_, 1e-12);
  }

  const std::vector<TrajectoryEvent> events{
    // On 12 mm after the start of the second segment, off 5 mm before its end
    event(1, TrajectoryEventAnchor::SEGMENT_START, 0.012),
    event(1, TrajectoryEventAnchor::SEGMENT_END, 0.005),
    // The same with a latency compensation of 40 ms
    event(1, TrajectoryEventAnchor::SEGMENT_START, 0.012, -0.04),
    event(1, TrajectoryEventAnchor::SEGMENT_END, 0.005, -0.04),
    // At the boundaries of the segments
    event(0, TrajectoryEventAnchor::SEGMENT_START, 0.0),
    event(0, TrajectoryEventAnchor::SEGMENT_END, 0.0),
    event(1, TrajectoryEventAnchor::SEGMENT_START, 0.0),
    event(2, TrajectoryEventAnchor::SEGMENT_END, 0.0),
    // Across a boundary: 10 mm before the start of the last segment lies in the second one
    event(2, TrajectoryEventAnchor::SEGMENT_START, -0.010),
    // Given as time
    event(2, TrajectoryEventAnchor::SEGMENT_END, 0.25, 0.01, TrajectoryEventPositionType::TIME),
  };
  const std::vector<double> expected{
    1.0 + (0.012 / speed),
    2.0 - (0.005 / speed),
    1.0 + (0.012 / speed) - 0.04,
    2.0 - (0.005 / speed) - 0.04,
    0.0,
    1.0,
    1.0,
    3.0,
    2.0 - (0.010 / speed),
    3.0 - 0.25 + 0.01,
  };

  const std::vector<ResolvedTrajectoryEvent> resolved = resolveTrajectoryEvents(arc_length, events);
  ASSERT_EQ(resolved.size(), events.size());
  for (std::size_t i = 0; i < resolved.size(); ++i)
  {
    SCOPED_TRACE("event " + std::to_string(i));
    EXPECT_EQ(resolved[i].status, TrajectoryEventStatus::RESOLVED);
    EXPECT_NEAR(resolved[i].time, expected[i], TIME_TOLERANCE);
    EXPECT_NEAR(resolved[i].arc_length, speed * (expected[i] - resolved[i].event.time_offset), 1e-12);
    EXPECT_EQ(resolved[i].event.payload.as<std::string>(), "payload " + std::to_string(events[i].segment));
  }

  // The convenience overload gives the same
  const std::vector<ResolvedTrajectoryEvent> direct = resolveTrajectoryEvents(program, *env_, events);
  for (std::size_t i = 0; i < resolved.size(); ++i)
    EXPECT_DOUBLE_EQ(direct[i].time, resolved[i].time);
}

/** @brief Uniform acceleration a from rest: the TCP has travelled d = r a t^2 / 2, so the event is at sqrt(2 d / (r a))
 */
TEST_F(ArcLengthEventsUnit, UniformAccelerationFromRest)  // NOLINT
{
  const double acceleration = 2.0;
  const Rotation rotation{ [=](double t) { return 0.5 * acceleration * t * t; },
                           [=](double t) { return acceleration * t; },
                           [=](double) { return acceleration; } };
  CompositeInstruction program = createProgram(rotation, { linspace(0.0, 0.25, 4), linspace(0.25, 0.5, 3) });

  const TcpArcLength arc_length(program, *env_);
  const double tangential = radius_ * acceleration;
  auto closed_form = [&](double d) { return std::sqrt(2.0 * d / tangential); };
  EXPECT_NEAR(arc_length.length(), 0.5 * tangential * 0.25, 1e-12);

  const std::vector<TrajectoryEvent> events{
    event(0, TrajectoryEventAnchor::SEGMENT_START, 0.001), event(0, TrajectoryEventAnchor::SEGMENT_START, 0.012),
    event(0, TrajectoryEventAnchor::SEGMENT_END, 0.0),     event(1, TrajectoryEventAnchor::SEGMENT_START, 0.0),
    event(1, TrajectoryEventAnchor::SEGMENT_END, 0.005),   event(1, TrajectoryEventAnchor::SEGMENT_END, 0.005, -0.02),
  };
  const double d0 = 0.5 * tangential * 0.25 * 0.25;
  const std::vector<double> expected{ closed_form(0.001),
                                      closed_form(0.012),
                                      0.25,
                                      0.25,
                                      closed_form(arc_length.length() - 0.005),
                                      closed_form(arc_length.length() - 0.005) - 0.02 };
  EXPECT_NEAR(arc_length.segmentArcLengths(0)[1], d0, 1e-12);

  const std::vector<ResolvedTrajectoryEvent> resolved = resolveTrajectoryEvents(arc_length, events);
  for (std::size_t i = 0; i < resolved.size(); ++i)
  {
    SCOPED_TRACE("event " + std::to_string(i));
    EXPECT_EQ(resolved[i].status, TrajectoryEventStatus::RESOLVED);
    EXPECT_NEAR(resolved[i].time, expected[i], TIME_TOLERANCE);
  }
}

/** @brief Uniform deceleration to rest at T: an event d before the end is at T - sqrt(2 d / (r a)) */
TEST_F(ArcLengthEventsUnit, UniformDecelerationToRest)  // NOLINT
{
  const double acceleration = 2.0;
  const double duration = 0.4;
  const Rotation rotation{ [=](double t) { return -0.5 * acceleration * (duration - t) * (duration - t); },
                           [=](double t) { return acceleration * (duration - t); },
                           [=](double) { return -acceleration; } };
  CompositeInstruction program = createProgram(rotation, { linspace(0.0, duration, 8) });

  const TcpArcLength arc_length(program, *env_);
  const double tangential = radius_ * acceleration;
  const auto resolved = resolveTrajectoryEvents(
      arc_length,
      { event(0, TrajectoryEventAnchor::SEGMENT_END, 0.005), event(0, TrajectoryEventAnchor::SEGMENT_END, 0.0005) });
  for (const auto& r : resolved)
  {
    EXPECT_EQ(r.status, TrajectoryEventStatus::RESOLVED);
    EXPECT_NEAR(r.time, duration - std::sqrt(2.0 * r.event.position / tangential), TIME_TOLERANCE);
  }
}

/** @brief Without accelerations the cubic, and without velocities the linear interpolation is implied */
TEST_F(ArcLengthEventsUnit, LowerOrderInterpolation)  // NOLINT
{
  const double rate = 0.8;
  const Rotation rotation{ [=](double t) { return rate * t; },
                           [=](double) { return rate; },
                           [](double) { return 0.0; } };
  for (const bool velocities : { true, false })
  {
    CompositeInstruction program =
        createProgram(rotation, { linspace(0.0, 0.5, 3), linspace(0.5, 1.0, 3) }, velocities, false);
    const TcpArcLength arc_length(program, *env_);
    const double speed = radius_ * rate;
    const auto resolved =
        resolveTrajectoryEvents(arc_length, { event(1, TrajectoryEventAnchor::SEGMENT_START, 0.012) });
    EXPECT_EQ(resolved[0].status, TrajectoryEventStatus::RESOLVED);
    EXPECT_NEAR(resolved[0].time, 0.5 + (0.012 / speed), TIME_TOLERANCE);
  }
}

/** @brief Events outside the program, before or after applying the offset, are reported and not clamped */
TEST_F(ArcLengthEventsUnit, OutOfRange)  // NOLINT
{
  const double rate = 0.5;
  const Rotation rotation{ [=](double t) { return rate * t; },
                           [=](double) { return rate; },
                           [](double) { return 0.0; } };
  CompositeInstruction program = createProgram(rotation, { linspace(0.0, 1.0, 4), linspace(1.0, 2.0, 4) });
  const TcpArcLength arc_length(program, *env_);
  const double speed = radius_ * rate;

  const auto resolved = resolveTrajectoryEvents(
      arc_length,
      {
          // Before the start and after the end of the path
          event(0, TrajectoryEventAnchor::SEGMENT_START, -0.001),
          event(1, TrajectoryEventAnchor::SEGMENT_START, (speed * 1.0) + 0.001),
          event(1, TrajectoryEventAnchor::SEGMENT_END, -0.001),
          // On the path, but the offset moves it outside the program
          event(0, TrajectoryEventAnchor::SEGMENT_START, 0.012, -0.05),
          event(1, TrajectoryEventAnchor::SEGMENT_END, 0.0, 0.001),
          // As time
          event(0, TrajectoryEventAnchor::SEGMENT_START, -0.1, 0.0, TrajectoryEventPositionType::TIME),
          event(1, TrajectoryEventAnchor::SEGMENT_END, -0.1, 0.0, TrajectoryEventPositionType::TIME),
          // No such segment
          event(2, TrajectoryEventAnchor::SEGMENT_START, 0.0),
      });

  EXPECT_EQ(resolved[0].status, TrajectoryEventStatus::BEFORE_START);
  EXPECT_TRUE(std::isnan(resolved[0].time));
  EXPECT_NEAR(resolved[0].arc_length, -0.001, 1e-15);
  EXPECT_EQ(resolved[1].status, TrajectoryEventStatus::AFTER_END);
  EXPECT_TRUE(std::isnan(resolved[1].time));
  EXPECT_EQ(resolved[2].status, TrajectoryEventStatus::AFTER_END);

  EXPECT_EQ(resolved[3].status, TrajectoryEventStatus::BEFORE_START);
  EXPECT_NEAR(resolved[3].time, (0.012 / speed) - 0.05, TIME_TOLERANCE);
  EXPECT_EQ(resolved[4].status, TrajectoryEventStatus::AFTER_END);
  EXPECT_NEAR(resolved[4].time, 2.001, TIME_TOLERANCE);

  EXPECT_EQ(resolved[5].status, TrajectoryEventStatus::BEFORE_START);
  EXPECT_NEAR(resolved[5].time, -0.1, 1e-15);
  EXPECT_TRUE(std::isnan(resolved[5].arc_length));
  EXPECT_EQ(resolved[6].status, TrajectoryEventStatus::AFTER_END);

  EXPECT_EQ(resolved[7].status, TrajectoryEventStatus::INVALID_SEGMENT);

  EXPECT_THROW(arc_length.time(-1e-9), std::out_of_range);                       // NOLINT
  EXPECT_THROW(arc_length.time(arc_length.length() + 1e-9), std::out_of_range);  // NOLINT
  EXPECT_THROW(arc_length.arcLength(2.0 + 1e-9), std::out_of_range);             // NOLINT
}

/** @brief Programs that are not time-parameterized are rejected */
TEST_F(ArcLengthEventsUnit, InvalidPrograms)  // NOLINT
{
  const Rotation rotation{ [](double t) { return t; }, [](double) { return 1.0; }, [](double) { return 0.0; } };
  CompositeInstruction single = createProgram(rotation, { { 0.0 } });
  EXPECT_THROW(TcpArcLength(single, *env_), std::runtime_error);  // NOLINT

  CompositeInstruction unordered = createProgram(rotation, { { 0.0, 0.5, 0.5 } });
  EXPECT_THROW(TcpArcLength(unordered, *env_), std::runtime_error);  // NOLINT

  CompositeInstruction program = createProgram(rotation, { { 0.0, 0.5 } });
  EXPECT_THROW(TcpArcLength(program, *env_, 0), std::runtime_error);  // NOLINT
}
