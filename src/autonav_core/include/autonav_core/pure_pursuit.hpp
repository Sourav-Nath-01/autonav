// Pure Pursuit path-tracking controller for a differential-drive robot, with the speed
// regulation heuristics that make it usable in practice (adaptive lookahead, slowing down
// in tight turns and near the goal, rotate-in-place when the path is behind the robot).
//
// Derivation and tuning notes: docs/pure_pursuit.md
#pragma once

#include <vector>

#include "autonav_core/geometry.hpp"

namespace autonav
{

struct PurePursuitConfig
{
  double desired_linear_vel{0.4};  ///< cruise speed [m/s]
  double max_angular_vel{1.5};     ///< [rad/s]

  /// Lookahead distance L = clamp(|v| * lookahead_time, min_lookahead_dist, max_lookahead_dist).
  double lookahead_time{1.5};
  double min_lookahead_dist{0.3};
  double max_lookahead_dist{0.9};

  /// Rotate in place when the lookahead point is more than this far off the heading [rad].
  double rotate_to_heading_angle{0.785};
  double rotate_to_heading_angular_vel{1.0};

  /// Slow down when the turning radius is smaller than this [m].
  double curvature_slowdown_radius{0.9};
  /// Slow down linearly within this distance of the end of the path [m].
  double approach_slowdown_dist{0.6};
  /// Floor for the regulated speed so the robot never stalls [m/s].
  double min_linear_vel{0.05};
};

struct VelocityCommand
{
  double linear{0.0};   ///< [m/s]
  double angular{0.0};  ///< [rad/s]
};

struct PurePursuitOutput
{
  VelocityCommand cmd;
  Point2D lookahead_point;  ///< in the robot frame, for visualisation
  double curvature{0.0};    ///< [1/m], positive = turning left
  bool rotating_in_place{false};
};

class PurePursuit
{
public:
  explicit PurePursuit(const PurePursuitConfig & config = PurePursuitConfig{});

  /// `path` is expressed in the robot frame (robot at the origin, facing +x) and should already
  /// be pruned so that it starts near the robot. `current_speed` is the measured linear speed.
  PurePursuitOutput computeCommand(const std::vector<Point2D> & path, double current_speed) const;

  double lookaheadDistance(double speed) const;

  /// First point along the path at distance `lookahead` from the origin, interpolated on the
  /// segment that crosses the lookahead circle. Returns the last point if the whole path is closer.
  static Point2D findLookaheadPoint(const std::vector<Point2D> & path, double lookahead);

  /// Length of the path measured from the origin through every point.
  static double remainingLength(const std::vector<Point2D> & path);

  const PurePursuitConfig & config() const {return config_;}

private:
  PurePursuitConfig config_;
};

}  // namespace autonav
