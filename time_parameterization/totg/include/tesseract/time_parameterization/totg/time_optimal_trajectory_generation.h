/*
 * Copyright (c) 2011-2012, Georgia Tech Research Corporation
 * All rights reserved.
 *
 * Author: Tobias Kunz <tobias@gatech.edu>
 * Date: 05/2012
 *
 * Humanoid Robotics Lab      Georgia Institute of Technology
 * Director: Mike Stilman     http://www.golems.org
 *
 * Algorithm details and publications:
 * http://www.golems.org/node/1570
 *
 * This file is provided under the following "BSD-style" License:
 *   Redistribution and use in source and binary forms, with or
 *   without modification, are permitted provided that the following
 *   conditions are met:
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
 *   CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 *   INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 *   MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *   DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 *   CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *   SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *   LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF
 *   USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 *   AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *   LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *   ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *   POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef TESSERACT_TIME_PARAMETERIZATION_TIME_OPTIMAL_TRAJECTORY_GENERATION_H
#define TESSERACT_TIME_PARAMETERIZATION_TIME_OPTIMAL_TRAJECTORY_GENERATION_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Core>
#include <limits>
#include <list>
#include <memory>
#include <optional>
#include <utility>
#include <vector>
#include <cassert>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/time_parameterization/fwd.h>
#include <tesseract/time_parameterization/time_parameterization.h>

namespace tesseract::time_parameterization
{
class TimeOptimalTrajectoryGeneration : public TimeParameterization
{
public:
  TimeOptimalTrajectoryGeneration(std::string name);

  /**
   * @brief Time the program's move instructions
   * @details A move instruction within the profile's min_angle_change of the last one kept, in every joint, is removed,
   * so the program can come back with fewer of them, and a composite made only of such repeats with none. At the end of
   * the program the last move of such a run, the goal, is kept instead of the first, unless another instruction lies
   * between them; the program then ends at the run's first move, within min_angle_change of the goal. The goal also
   * replaces the kept moves before it that are within min_angle_change of it, so a removed move lies within twice
   * min_angle_change of a kept one's input position. When nothing moves, only the first move instruction is kept.
   * Other instructions keep their place relative to the motion. Where the path turns back, or a corner would blend
   * at a radius below 1e-4, the motion stops: the waypoint there has zero velocity and the acceleration the motion
   * leaves it with, or the one it stops with where the move into it has the lower acceleration scaling factor. Throws
   * if the profile's min_angle_change is below 1e-5. The motion starts and ends at rest, unless the profile's
   * use_start_velocity or use_end_velocity takes the first or last waypoint's velocity instead.
   *
   * A waypoint at a blended corner is moved onto the blend, where its time, velocity and acceleration are taken, by up
   * to the profile's path_tolerance (the Euclidean distance in joint space). It stays within the joint ranges of the
   * waypoints around it, but contact checks run before this do not see the moved position, and callers that match
   * output waypoints to input ones by position do not find it. Instructions after it, such as I/O, run at the moved
   * position. Time the planned positions: run on its own output, compute moves these waypoints again. The motion is
   * exact at the waypoints only: between them a controller's interpolation does not follow the time-optimal profile, so
   * on sparse waypoints it can exceed the limits. The profile's upsample_dt or upsample_num_waypoints inserts waypoints
   * on the profile between the kept ones, at most upsample_dt apart within rounding, or until there are
   * upsample_num_waypoints of them. Each is a copy of the move instruction it precedes, with its own UUID, no effort,
   * and the parent UUID of that move, or its UUID when it has no parent. Inserted waypoints on a blend are off the
   * input's segments as the waypoints moved onto it are. Throws if both are set, or either is negative, or upsample_dt
   * is not finite. Fails, leaving the waypoints as they were, if the inserted waypoints would be too close together for
   * their times to increase.
   *
   * A move whose profile name selects a TimeOptimalTrajectoryGenerationMoveProfile in this planner's namespace scales
   * the limits along the motion into its waypoint by that profile's factors instead of the composite profile's. The
   * start and end velocities are checked against the limits of the first and last motions. Throws if a selected move
   * profile's factor is not in (0, 1].
   *
   * The trajectory limits acceleration, not jerk: the acceleration jumps at the profile's switches, and a controller's
   * smooth interpolation briefly exceeds the acceleration limit across a jump, however densely the profile is
   * sampled. Smooth the output, for example with RuckigTrajectorySmoothing, where that matters.
   */
  bool compute(tesseract::command_language::CompositeInstruction& composite_instruction,
               const tesseract::environment::Environment& env,
               const tesseract::common::ProfileDictionary& profiles) const override;
};

namespace totg
{
/** @brief Factors that scale the velocity and acceleration limits along a stretch of a path */
struct LimitScale
{
  double velocity{ 1.0 };
  double acceleration{ 1.0 };
  bool operator==(const LimitScale& other) const
  {
    return velocity == other.velocity && acceleration == other.acceleration;
  }
};

class PathSegment
{
public:
  PathSegment() = default;
  PathSegment(double length) : length_(length) {}

  virtual ~PathSegment() = default;
  PathSegment(const PathSegment&) = default;
  PathSegment& operator=(const PathSegment&) = default;
  PathSegment(PathSegment&&) = default;
  PathSegment& operator=(PathSegment&&) = default;

  double getLength() const { return length_; }
  virtual Eigen::VectorXd getConfig(double s) const = 0;
  /** @brief Write the tangent at s into tangent, resizing it to the path's dimension */
  virtual void getTangent(double s, Eigen::VectorXd& tangent) const = 0;
  /** @brief Write the curvature at s into curvature, resizing it to the path's dimension */
  virtual void getCurvature(double s, Eigen::VectorXd& curvature) const = 0;
  /** @brief Write the tangent and the curvature at s, equal to getTangent and getCurvature */
  virtual void getTangentAndCurvature(double s, Eigen::VectorXd& tangent, Eigen::VectorXd& curvature) const
  {
    getTangent(s, tangent);
    getCurvature(s, curvature);
  }
  virtual std::list<double> getSwitchingPoints() const = 0;
  virtual std::unique_ptr<PathSegment> clone() const = 0;

  double position_{ 0 };
  LimitScale limit_scale_;

protected:
  double length_{ 0 };
};

/** @brief A path position resolved to the segment it lies on */
struct SegmentPosition
{
  /** @brief The segment, owned by the path, so valid while the path is */
  const PathSegment* segment{ nullptr };
  /** @brief The position along the segment, measured from its start */
  double s{ 0 };
};

/**
 * @brief A piecewise linear path through waypoints, with its corners blended
 * @details getConfig, getTangent, getCurvature, getLimitScale and getSegmentPosition resume their segment lookup from
 * the last one, so they must not be called concurrently on one object.
 */
class Path
{
public:
  /**
   * @brief Build a path through the waypoints, blending each corner within max_deviation
   * @details With max_deviation <= 0, the default included, the corners are left unblended, and a Trajectory along
   * them reports velocity jumps that no finite acceleration can follow. TimeOptimalTrajectoryGeneration::compute
   * rejects such a tolerance. A line or blend of zero length is left out.
   *
   * Entry i of limit_scales scales the limits along the motion into waypoint i, entry 0 being ignored; a blend at a
   * waypoint is split at its middle, where the waypoint lies, when the two entries differ: the half before takes entry
   * i, the half after entry i + 1. Empty means all 1.
   * @throws std::invalid_argument with fewer than two waypoints, with a waypoint that is not finite or whose size
   * differs from the first waypoint's, with waypoints that all coincide, with waypoints whose path length is not
   * finite, with a blend whose start or end is not finite, with limit_scales non-empty and of a size other than the
   * number of waypoints, or with a factor of entries 1 onwards that is not finite and positive
   */
  Path(const std::list<Eigen::VectorXd>& path,
       double max_deviation = 0.0,
       const std::vector<LimitScale>& limit_scales = {});
  ~Path() = default;
  Path(const Path& path);
  Path& operator=(const Path&) = delete;
  Path(Path&&) = delete;
  Path& operator=(Path&&) = delete;

  double getLength() const;
  Eigen::VectorXd getConfig(double s) const;
  Eigen::VectorXd getTangent(double s) const;
  Eigen::VectorXd getCurvature(double s) const;
  /** @brief Write the tangent at s into tangent, resizing it to the path's dimension */
  void getTangent(double s, Eigen::VectorXd& tangent) const;
  /** @brief Write the curvature at s into curvature, resizing it to the path's dimension */
  void getCurvature(double s, Eigen::VectorXd& curvature) const;
  /** @brief Write the tangent and the curvature at s, equal to getTangent and getCurvature, from one segment lookup */
  void getTangentAndCurvature(double s, Eigen::VectorXd& tangent, Eigen::VectorXd& curvature) const;
  double getNextSwitchingPoint(double s, bool& discontinuity) const;
  /**
   * @brief Whether the path turns back on itself at a waypoint, where the path velocity must come to zero; a Trajectory
   * along it is invalid, so split such a path there and time the pieces from rest to rest
   */
  bool hasReversal() const;
  const std::list<std::pair<double, bool>>& getSwitchingPoints() const&;
  /** @brief A copy, so that it outlives the temporary path */
  std::list<std::pair<double, bool>> getSwitchingPoints() const&&;
  /** @brief The positions where one segment ends and the next starts, ascending; neither 0 nor the path's length */
  const std::vector<double>& getSegmentEnds() const&;
  /** @brief A copy, so that it outlives the temporary path */
  std::vector<double> getSegmentEnds() const&&;
  const std::vector<double>& getMapping() const;
  /**
   * @brief Whether waypoint i is a corner blended by an arc of positive length; the path then misses it, and passes the
   * arc's middle at getMapping()[i]
   */
  bool isBlended(std::size_t i) const;
  /**
   * @brief The limit factors of the segment at path position s
   * @details At a segment's start position this is that segment, the one after the join; any position short of it reads
   * the segment before. The two sides of a limit step are read this way
   */
  LimitScale getLimitScale(double s) const;
  /**
   * @brief The segment at path position s, found by a single lookup, and s's position along it
   * @details The segment's getTangent, getCurvature and limit_scale_ at that position are bit for bit what getTangent,
   * getCurvature and getLimitScale return at s, so one call serves a caller that needs several of them
   */
  SegmentPosition getSegmentPosition(double s) const;
  /** @brief Whether s is the start of a segment whose limit factors differ from those of the previous segment */
  bool isLimitStep(double s) const;
  /**
   * @brief Whether s coincides with a limit step: lies within the rounding of computed positions of one, too close for
   * slopes read between the two to rise above rounding. A switching point other than a discontinuity that lies there is
   * that step: it is no switching point candidate of its own, and no neighbour that bounds another switching point's
   * reads
   */
  bool coincidesWithLimitStep(double s) const;
  /**
   * @brief Whether getLimitScale reads a different velocity factor at s than just short of it, s being the start of a
   * segment
   */
  bool isVelocityLimitStep(double s) const;
  /** @brief The first position past s where isVelocityLimitStep holds, or infinity if there is none */
  double getNextVelocityLimitStep(double s) const;

private:
  PathSegment* getPathSegment(double& s) const;
  double length_{ 0 };
  std::vector<double> mapping_;
  std::vector<bool> blended_;
  std::list<std::pair<double, bool>> switching_points_;
  std::vector<double> segment_ends_;
  bool has_reversal_{ false };
  /**
   * @brief The start positions of the segments that change the limit factors, ascending; each is the segment's own
   * position_, which isLimitStep matches exactly
   */
  std::vector<double> limit_steps_;
  /** @brief The positions isVelocityLimitStep holds at, ascending; each is a segment's own position_ */
  std::vector<double> velocity_limit_steps_;
  std::list<std::unique_ptr<PathSegment>> path_segments_;
  /** @brief The segment the last lookup found, where the next one starts */
  mutable std::list<std::unique_ptr<PathSegment>>::const_iterator cursor_;
};

/** @brief Structure to store path data sampled at a point in time. */
struct PathData
{
  double prev_path_pos{ 0 };
  double prev_path_vel{ 0 };
  double prev_time{ 0 };
  double path_pos{ 0 };
  double path_vel{ 0 };
  double time{ 0 };
  /** @brief The path acceleration, constant over the integration step that contains time */
  double path_acc{ 0 };
};

/**
 * @brief A time-optimal trajectory along a path
 * @details getPathData and getTime resume their step lookup from the last one, and getPosition, getVelocity and
 * getAcceleration look up the path, so none of them may be called concurrently on one object.
 */
class Trajectory
{
public:
  /**
   * @brief Generates a time-optimal trajectory
   * @param path Path that will be parameterized
   * @param max_velocity Maximum velocity per joint, one per path dimension, none negative
   * @param max_acceleration Maximum acceleration per joint, one per path dimension, none negative
   * @param time_step Time step used when integrating forward and backward. At a discontinuity of the limit curve the
   * first steps of both passes last this long, or up to a nearer segment end, so a longer time step can lower the path
   * velocity there
   * @param start_path_velocity The path velocity the trajectory starts at
   * @param end_path_velocity The path velocity the trajectory ends at
   * @details Invalid if the time step is not positive, a limit's size is not the path's dimension, the path velocity
   * stalls at zero with zero acceleration, the duration is not finite, or the path has a reversal (Path::hasReversal).
   * Also invalid if either path velocity is negative or not finite, if it exceeds the limit at its end of the path
   * (within rounding of it, the limit is taken instead), if the path does not leave room to slow down from the start
   * velocity for a later limit, or if the end velocity is out of reach
   */
  Trajectory(const Path& path,
             const Eigen::VectorXd& max_velocity,
             const Eigen::VectorXd& max_acceleration,
             double time_step = 0.001,
             double start_path_velocity = 0.0,
             double end_path_velocity = 0.0);

  /** @brief Call this method after constructing the object to make sure the
     trajectory generation succeeded without errors. If this method returns
     false, all other methods have undefined behavior. **/
  bool isValid() const;

  /// @brief Returns the optimal duration of the trajectory
  double getDuration() const;

  /**
   * @brief Return the path data for a given point in time
   * @details A time before 0 or after getDuration() reads the first or last point, and a NaN time gives a NaN path
   * position and velocity. At the time of a step on a limit step the acceleration has a value on each side: this reads
   * the side with the lower acceleration factor, whose value lies within the limits of both, and the side after the
   * step at equal factors. On the side before the step, the path position read is the largest below the step, so the
   * tangent and curvature are those of the segment there
   */
  PathData getPathData(double time) const;
  /** @brief Return the position/configuration vector for a given point in time */
  Eigen::VectorXd getPosition(const PathData& data) const;
  /** @brief Return the velocity vector for a given point in time */
  Eigen::VectorXd getVelocity(const PathData& data) const;
  /**
   * @brief Return the acceleration vector for a given point in time
   * @details Reads path_pos, path_vel and path_acc only, as getPathData sets them
   */
  Eigen::VectorXd getAcceleration(const PathData& data) const;
  /**
   * @brief get the time given a position on the trajectory
   * @details pos must lie within [0, the path's length]. Outside it, debug builds assert, and other builds read the
   * time off the first or last step
   */
  double getTime(double pos) const;

  /**
   * @brief Write time, velocity and acceleration to the waypoints at the path's points, and move waypoints at blended
   * corners onto the blend, where the path passes them
   * @param trajectory The waypoints
   * @param kept For each point of the path, the index in trajectory of the waypoint at it; waypoints not listed are
   * left as they are
   * @details A path with more joints than the waypoints, such as one with a joint appended to keep it from turning
   * back, writes its first trajectory.dof() joints
   * @return False, leaving the waypoints unchanged, if kept does not match the path, the path has fewer joints than the
   * waypoints, or the times would not strictly increase
   */
  bool assignData(InstructionsTrajectory& trajectory, const std::vector<std::size_t>& kept) const;

  /** @brief What assignData writes to the waypoint at one of the path's points */
  struct PointState
  {
    double time{ 0 };
    Eigen::VectorXd velocity;
    Eigen::VectorXd acceleration;
    /** @brief Set at a blended corner only: where the path passes it, which the waypoint is moved to */
    std::optional<Eigen::VectorXd> position;
  };

  /**
   * @brief The states assignData writes, one for each of the path's points, with every time time_offset later, for a
   * trajectory that continues another
   * @return Nothing, logged, if the times would not strictly increase
   */
  std::optional<std::vector<PointState>> getPointStates(double time_offset = 0.0) const;

private:
  struct TrajectoryStep
  {
    TrajectoryStep() = default;
    TrajectoryStep(double path_pos, double path_vel) : path_pos_(path_pos), path_vel_(path_vel)
    {
      assert(!std::isnan(path_pos));
      assert(!std::isnan(path_vel));
    }
    double path_pos_{ 0 };
    double path_vel_{ 0 };
    double time_{ 0 };
    /** @brief The path acceleration of the step that ends here */
    double path_acc_{ 0 };
  };

  /**
   * @param resume_at_step_down Whether path_pos lies just short of a step down of the limit curve on which the forward
   * pass stopped: a limit step, or a segment end where the acceleration limit curve steps down
   * @param zero_tangent Set if the switching point found is one where a joint's tangent vanishes, off a discontinuity
   * of the limit curve (Kunz and Stilman 2012, (39)), where before_acceleration and after_acceleration are zero, the
   * only acceleration that conforms with the phase plane's vector field there (Section VII-A.2); cleared otherwise
   * @return True at the end of the path
   */
  bool getNextSwitchingPoint(double path_pos,
                             bool resume_at_step_down,
                             TrajectoryStep& next_switching_point,
                             double& before_acceleration,
                             double& after_acceleration,
                             bool& zero_tangent);
  /**
   * @param discontinuity Set if the switching point found lies on a discontinuity of the limit curve (Kunz and Stilman
   * 2012, (38)), whose velocity and accelerations leaveDiscontinuity sets
   */
  bool getNextAccelerationSwitchingPoint(double path_pos, TrajectoryStep& next_switching_point, bool& discontinuity);
  /** @brief A read of the path at one position: its tangent, its curvature and the limit factors there */
  struct PathRead
  {
    Eigen::VectorXd tangent;
    Eigen::VectorXd curvature;
    LimitScale scale;
  };
  /**
   * @brief The constant acceleration of the first step of a pass from path_pos at path_vel, searched for as the
   * extreme, the greatest forward and the least backward, that lies within the bounds at both of the step's ends and
   * does not turn the step back
   * @details The search takes the accelerations the step's end admits to form an interval, which holds to first order
   * in the time step. A backward step that ends before the path's start has no end to read: it is admitted at the
   * minimum at its start, unless that turns it back
   * @param start The path read at the step's start, on the side the step lies on
   * @param margin Set to a signed slack, at least zero exactly where an acceleration is returned; its size only steers
   * leaveDiscontinuity's search
   * @return The acceleration the search finds, which lies within the bounds read at both of the step's ends; NaN where
   * it finds none
   */
  double firstStepAcceleration(double path_pos, double path_vel, bool forward, const PathRead& start, double& margin);
  /**
   * @brief Set the accelerations of the first steps of both passes from a switching point at a discontinuity, lowering
   * its velocity, where they admit none, by a search towards the highest from which both admit an acceleration
   * within the bounds at both of their ends. A velocity it finds above rest admits both; the steps are of the full
   * time step, so that velocity depends on it. Where not even rest admits both, the switching point is left at rest
   * with the bounds read there on each side
   */
  void leaveDiscontinuity(TrajectoryStep& switching_point, double& before_acceleration, double& after_acceleration);
  /** @param resume_at_step_down As for getNextSwitchingPoint */
  bool getNextVelocitySwitchingPoint(double path_pos,
                                     bool resume_at_step_down,
                                     TrajectoryStep& next_switching_point,
                                     double& before_acceleration,
                                     double& after_acceleration);
  /**
   * @brief Integrate forward from the trajectory's last step, at the maximum acceleration and along the velocity curve
   * @details A step whose ends share no acceleration within their bounds (Pham and Pham 2018, (22)) is halved until
   * they do, until its end lies above the acceleration limit curve, which is left to the hit check, or until it no
   * longer leaves its start, when it is taken at the full time step, with no more guarantee than an unhalved step
   * @param stopped_at_step_down Set if the pass stopped on a step down of the limit curve, at a limit step or at a
   * segment end where the acceleration limit curve steps down: its last step then lies on the step, above the limit
   * after it and, at a segment end that is no limit step, within the acceleration limit curve before it and not
   * above the velocity limit curve there
   * @param from_zero_tangent Whether the trajectory's last step is a switching point for which getNextSwitchingPoint
   * set zero_tangent: the pass's first step is then not halved
   * @return True at the end of the path or on an invalid trajectory; false where the next switching point is needed
   */
  bool integrateForward(std::list<TrajectoryStep>& trajectory,
                        double acceleration,
                        bool& stopped_at_step_down,
                        bool from_zero_tangent);
  /**
   * @brief Integrate backward from path_pos at the minimum acceleration until the pass meets start_trajectory
   * @details Steps are halved as in integrateForward; an end above the acceleration limit curve is left to the
   * crossing test before the next step
   * @param from_zero_tangent Whether path_pos is a switching point for which getNextSwitchingPoint set zero_tangent:
   * the pass's first step is then not halved
   */
  void integrateBackward(std::list<TrajectoryStep>& start_trajectory,
                         double path_pos,
                         double path_vel,
                         double acceleration,
                         bool from_zero_tangent);
  /**
   * @brief Read the least and the greatest path acceleration within the joint acceleration limits at a path position
   * and velocity, in one pass over the joints. Above the acceleration limit curve the least exceeds the greatest
   */
  void getPathAccelerationBounds(double path_position,
                                 double path_velocity,
                                 double& min_acceleration,
                                 double& max_acceleration) const;
  /** @brief The bounds getPathAccelerationBounds reads, from the tangent, curvature and limit factors of a read */
  void boundPathAcceleration(const Eigen::VectorXd& tangent,
                             const Eigen::VectorXd& curvature,
                             const LimitScale& scale,
                             double path_velocity,
                             double& min_acceleration,
                             double& max_acceleration) const;
  /** @brief One of the two bounds getPathAccelerationBounds reads */
  double getMinMaxPathAcceleration(double path_position, double path_velocity, bool max);
  double getMinMaxPhaseSlope(double path_position, double path_velocity, bool max);
  double getAccelerationMaxPathVelocity(double path_pos) const;
  double getVelocityMaxPathVelocity(double path_pos) const;
  /** @brief The derivative of the acceleration curve, a central difference over step on each side of path_pos */
  double getAccelerationMaxPathVelocityDeriv(double path_pos, double step = 0.000001);
  double getVelocityMaxPathVelocityDeriv(double path_pos);
  /** @brief The limit curve, the lower of the acceleration and velocity curves */
  double getMaxPathVelocity(double path_pos) const;
  /**
   * @brief The derivative of the limit curve, that of whichever curve is the lower one at path_pos, the acceleration
   * curve's a central difference over step on each side
   */
  double getMaxPathVelocityDeriv(double path_pos, double step = 0.000001);
  /**
   * @brief How far inside each side of the switching point at path_pos it is read: 1e-6, or a third of the distance to
   * the neighbouring switching point on that side where that is closer than 3e-6, so that the reads at that distance,
   * the derivatives at twice it and their finite differences over it stay between the two points. A switching point
   * that coincides with a limit step is no neighbour of its own: it is that step; nor is one that coincides with
   * path_pos, the same point
   * @return The distances before and after path_pos
   */
  std::pair<double, double> readOffsets(double path_pos) const;
  /**
   * @brief Write the tangent at path_pos into tangent_buffer_, and the curvature into curvature_buffer_ if curvature is
   * set, computing only what a last read at the same position left out
   * @return The limit factors at path_pos
   */
  LimitScale readPath(double path_pos, bool curvature) const;

  std::list<TrajectoryStep>::const_iterator getTrajectorySegment(double time) const;
  std::list<TrajectoryStep>::const_iterator getTrajectorySegmentFromDist(double pos) const;

  Path path_;
  Eigen::VectorXd max_velocity_;
  Eigen::VectorXd max_acceleration_;
  Eigen::Index joint_num_;
  bool valid_{ true };
  std::list<TrajectoryStep> trajectory_;
  std::list<TrajectoryStep> end_trajectory_;  // non-empty only if the trajectory generation failed.

  const double time_step_;  // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)

  /** @brief The last time and path position looked up, and the steps they found; a copy starts over */
  struct LookupCache
  {
    LookupCache() = default;
    ~LookupCache() = default;
    LookupCache(const LookupCache& /*other*/) {}
    LookupCache& operator=(const LookupCache&) = delete;
    LookupCache(LookupCache&&) = delete;
    LookupCache& operator=(LookupCache&&) = delete;

    /** @brief NaN until the first lookup, so that one starts at the first step */
    double time{ std::numeric_limits<double>::quiet_NaN() };
    std::list<TrajectoryStep>::const_iterator time_segment;
    double path_pos{ std::numeric_limits<double>::quiet_NaN() };
    std::list<TrajectoryStep>::const_iterator path_pos_segment;
  };
  mutable LookupCache lookup_;

  /**
   * @brief The limit evaluations' tangent and curvature, reused so that an evaluation allocates nothing
   * @details Only readPath writes them, and every limit evaluation reads through it, so the evaluations are not
   * reentrant
   */
  mutable Eigen::VectorXd tangent_buffer_;
  mutable Eigen::VectorXd curvature_buffer_;
  /** @brief The position of the last read, NaN before the first */
  mutable double read_path_pos_{ std::numeric_limits<double>::quiet_NaN() };
  /** @brief Whether curvature_buffer_ holds the curvature at read_path_pos_ */
  mutable bool read_curvature_{ false };
  /** @brief The limit factors at read_path_pos_ */
  mutable LimitScale read_scale_;
  /**
   * @brief Per joint whose tangent is not zero, its acceleration limit times the segment's acceleration factor, over
   * the tangent's magnitude
   */
  mutable Eigen::VectorXd acceleration_over_tangent_;
  /** @brief Per joint whose tangent is not zero, its curvature over its tangent */
  mutable Eigen::VectorXd curvature_over_tangent_;
};

/**
 * @brief The number of equal parts to split each interval into: the fewest that are, within rounding, at most max_part
 * long
 * @details Every interval gets at least one part, and none more than 2^52, which takes precedence over max_part. An
 * interval no longer than its end time, split that often, has parts below twice the rounding of that time. The
 * intervals must be finite and not negative, and max_part above 0
 */
std::vector<std::size_t> splitIntervalsWithin(const std::vector<double>& intervals, double max_part);

/**
 * @brief The number of equal parts to split each interval into, num_parts in all, making the longest part as short as
 * it can be
 * @details Every interval gets at least one part, so with no more parts than intervals each gets one. Each further part
 * goes to the interval whose parts are longest, the earlier one on a tie. The intervals must be finite and not
 * negative
 */
std::vector<std::size_t> splitIntervalsInto(const std::vector<double>& intervals, std::size_t num_parts);
}  // namespace totg
}  // namespace tesseract::time_parameterization

#endif
