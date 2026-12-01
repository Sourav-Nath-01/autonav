#include "autonav_localization/conversions.hpp"

#include <cmath>
#include <stdexcept>

namespace autonav_localization
{

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  // Standard ZYX extraction, keeping only the z component.
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

autonav::Pose2D poseFromMsg(const geometry_msgs::msg::Pose & msg)
{
  return {msg.position.x, msg.position.y, yawFromQuaternion(msg.orientation)};
}

geometry_msgs::msg::Pose poseToMsg(const autonav::Pose2D & pose)
{
  geometry_msgs::msg::Pose msg;
  msg.position.x = pose.x;
  msg.position.y = pose.y;
  msg.position.z = 0.0;
  msg.orientation = quaternionFromYaw(pose.theta);
  return msg;
}

void covarianceToMsg(
  const Eigen::Matrix3d & cov, std::array<double, 36> & msg, double unused_variance)
{
  msg.fill(0.0);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      msg[static_cast<std::size_t>(kCovarianceAxis[i] * 6 + kCovarianceAxis[j])] = cov(i, j);
    }
  }
  // z, roll and pitch are not estimated; give them a tiny variance rather than zero.
  for (const int axis : {2, 3, 4}) {
    msg[static_cast<std::size_t>(axis * 6 + axis)] = unused_variance;
  }
}

Eigen::Matrix3d covarianceFromMsg(const std::array<double, 36> & msg)
{
  Eigen::Matrix3d cov;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      cov(i, j) = msg[static_cast<std::size_t>(kCovarianceAxis[i] * 6 + kCovarianceAxis[j])];
    }
  }
  return cov;
}

autonav::LaserScan2D scanFromMsg(const sensor_msgs::msg::LaserScan & msg)
{
  autonav::LaserScan2D scan;
  scan.angle_min = msg.angle_min;
  scan.angle_increment = msg.angle_increment;
  scan.range_min = msg.range_min;
  scan.range_max = msg.range_max;
  scan.ranges = msg.ranges;
  return scan;
}

autonav::OccupancyGrid gridFromMsg(const nav_msgs::msg::OccupancyGrid & msg)
{
  const double origin_yaw = yawFromQuaternion(msg.info.origin.orientation);
  if (std::abs(origin_yaw) > 1e-6) {
    throw std::invalid_argument(
      "autonav::OccupancyGrid assumes an axis-aligned map, but this one is rotated by " +
      std::to_string(origin_yaw) + " rad");
  }
  const auto expected = static_cast<std::size_t>(msg.info.width) * msg.info.height;
  if (msg.data.size() != expected) {
    throw std::invalid_argument(
      "OccupancyGrid data size " + std::to_string(msg.data.size()) + " does not match " +
      std::to_string(msg.info.width) + "x" + std::to_string(msg.info.height));
  }

  autonav::OccupancyGrid grid(
    static_cast<int>(msg.info.width), static_cast<int>(msg.info.height), msg.info.resolution,
    msg.info.origin.position.x, msg.info.origin.position.y);
  // Both types are row-major starting at the origin cell and share the -1/0..100 convention.
  grid.data() = msg.data;
  return grid;
}

nav_msgs::msg::OccupancyGrid gridToMsg(
  const autonav::OccupancyGrid & grid, const std::string & frame_id)
{
  nav_msgs::msg::OccupancyGrid msg;
  msg.header.frame_id = frame_id;
  msg.info.width = static_cast<std::uint32_t>(grid.width());
  msg.info.height = static_cast<std::uint32_t>(grid.height());
  msg.info.resolution = static_cast<float>(grid.resolution());
  msg.info.origin.position.x = grid.originX();
  msg.info.origin.position.y = grid.originY();
  msg.info.origin.orientation.w = 1.0;
  msg.data = grid.data();
  return msg;
}

}  // namespace autonav_localization
