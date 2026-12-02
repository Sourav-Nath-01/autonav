// Geometry glue between Nav2's costmap/path messages and the plain types in autonav_core.
//
// These functions take an explicit GridGeometry rather than a Costmap2D so they can be
// unit-tested without constructing a costmap or starting a ROS graph. Both plugins are
// then thin enough that what is left in them is lifecycle plumbing, not arithmetic.
#pragma once

#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/path.hpp>

#include "autonav_core/astar_planner.hpp"
#include "autonav_core/geometry.hpp"

namespace autonav_nav2_plugins
{

/// The placement of a grid in the world: metres per cell and the world position of the
/// outer corner of cell (0, 0). Mirrors what nav2_costmap_2d::Costmap2D exposes.
struct GridGeometry
{
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
};

/// Continuous cell coordinates -> world metres. An integer cell coordinate is the cell
/// *centre*, which is the convention autonav::smoothPath produces.
autonav::Point2D cellToWorld(const GridGeometry & geometry, const autonav::Point2D & cell);

/// World metres -> continuous cell coordinates. Inverse of cellToWorld().
autonav::Point2D worldToCell(const GridGeometry & geometry, const autonav::Point2D & world);

/// Turn a smoothed path in cell coordinates into a nav_msgs/Path in world coordinates.
///
/// Each pose's heading points at the next point, so a controller that cares about
/// orientation sees something sensible. The final pose takes `goal_yaw`, because the goal's
/// own orientation is what the user asked for and cannot be inferred from the geometry.
nav_msgs::msg::Path buildPath(
  const std::vector<autonav::Point2D> & cells, const GridGeometry & geometry,
  const std::string & frame_id, const builtin_interfaces::msg::Time & stamp, double goal_yaw);

/// Express a global plan in the robot's frame and drop the part already behind it.
///
/// Pure Pursuit expects a path starting near the robot, with the robot at the origin facing
/// +x. Without the pruning the lookahead circle can latch onto a point the robot has already
/// passed -- on a path that doubles back, that stalls the robot or drives it backwards.
///
/// `robot` is the robot's pose in the plan's frame. Points closer to the start than the
/// nearest point are removed; `keep_behind` metres of path before the nearest point are kept
/// so the controller still has context for interpolation.
std::vector<autonav::Point2D> transformPlanToRobotFrame(
  const nav_msgs::msg::Path & plan, const autonav::Pose2D & robot, double keep_behind = 0.0);

/// Index of the plan pose closest to `robot`, or 0 for an empty plan.
std::size_t findClosestPoseIndex(const nav_msgs::msg::Path & plan, const autonav::Pose2D & robot);

}  // namespace autonav_nav2_plugins
