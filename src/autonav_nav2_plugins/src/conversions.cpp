#include "autonav_nav2_plugins/conversions.hpp"

#include <cmath>
#include <limits>

#include <tf2/LinearMath/Quaternion.hpp>

namespace autonav_nav2_plugins
{
namespace
{

geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  geometry_msgs::msg::Quaternion msg;
  msg.x = q.x();
  msg.y = q.y();
  msg.z = q.z();
  msg.w = q.w();
  return msg;
}

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

autonav::Point2D cellToWorld(const GridGeometry & geometry, const autonav::Point2D & cell)
{
  // +0.5 because cell (0, 0)'s centre sits half a cell inside the origin corner.
  return {
    geometry.origin_x + (cell.x + 0.5) * geometry.resolution,
    geometry.origin_y + (cell.y + 0.5) * geometry.resolution};
}

autonav::Point2D worldToCell(const GridGeometry & geometry, const autonav::Point2D & world)
{
  return {
    (world.x - geometry.origin_x) / geometry.resolution - 0.5,
    (world.y - geometry.origin_y) / geometry.resolution - 0.5};
}

nav_msgs::msg::Path buildPath(
  const std::vector<autonav::Point2D> & cells, const GridGeometry & geometry,
  const std::string & frame_id, const builtin_interfaces::msg::Time & stamp, double goal_yaw)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = frame_id;
  path.header.stamp = stamp;
  path.poses.reserve(cells.size());

  for (std::size_t i = 0; i < cells.size(); ++i) {
    const auto world = cellToWorld(geometry, cells[i]);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = world.x;
    pose.pose.position.y = world.y;
    pose.pose.position.z = 0.0;

    double yaw = goal_yaw;
    if (i + 1 < cells.size()) {
      const auto next = cellToWorld(geometry, cells[i + 1]);
      // Duplicate consecutive points would make atan2(0, 0) meaningless; inherit instead.
      if (std::hypot(next.x - world.x, next.y - world.y) > 1e-9) {
        yaw = std::atan2(next.y - world.y, next.x - world.x);
      } else if (!path.poses.empty()) {
        yaw = yawFromQuaternion(path.poses.back().pose.orientation);
      }
    }
    pose.pose.orientation = yawToQuaternion(yaw);
    path.poses.push_back(pose);
  }
  return path;
}

std::size_t findClosestPoseIndex(
  const nav_msgs::msg::Path & plan, const autonav::Pose2D & robot)
{
  std::size_t best = 0;
  double best_distance = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < plan.poses.size(); ++i) {
    const auto & p = plan.poses[i].pose.position;
    const double d = std::hypot(p.x - robot.x, p.y - robot.y);
    if (d < best_distance) {
      best_distance = d;
      best = i;
    }
  }
  return best;
}

std::vector<autonav::Point2D> transformPlanToRobotFrame(
  const nav_msgs::msg::Path & plan, const autonav::Pose2D & robot, double keep_behind)
{
  std::vector<autonav::Point2D> result;
  if (plan.poses.empty()) {
    return result;
  }

  std::size_t start = findClosestPoseIndex(plan, robot);
  // Walk back from the closest point until `keep_behind` metres of path are retained.
  if (keep_behind > 0.0) {
    double walked = 0.0;
    while (start > 0) {
      const auto & a = plan.poses[start].pose.position;
      const auto & b = plan.poses[start - 1].pose.position;
      walked += std::hypot(a.x - b.x, a.y - b.y);
      --start;
      if (walked >= keep_behind) {
        break;
      }
    }
  }

  const double c = std::cos(robot.theta);
  const double s = std::sin(robot.theta);
  result.reserve(plan.poses.size() - start);
  for (std::size_t i = start; i < plan.poses.size(); ++i) {
    const auto & p = plan.poses[i].pose.position;
    // Inverse of the robot's pose applied to the point: R(-theta) * (p - robot).
    const double dx = p.x - robot.x;
    const double dy = p.y - robot.y;
    result.push_back({c * dx + s * dy, -s * dx + c * dy});
  }
  return result;
}

}  // namespace autonav_nav2_plugins
