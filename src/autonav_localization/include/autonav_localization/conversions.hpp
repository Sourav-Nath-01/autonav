// Translation between ROS 2 messages and the plain C++ types in autonav_core.
//
// autonav_core deliberately knows nothing about ROS, so every node needs this layer.
// Keeping it here (rather than inline in the nodes) means the index arithmetic for
// quaternions and the flattened 6x6 covariance is unit-tested instead of trusted.
#pragma once

#include <array>
#include <string>

#include <Eigen/Dense>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_with_covariance.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "autonav_core/geometry.hpp"
#include "autonav_core/occupancy_grid.hpp"
#include "autonav_core/particle_filter.hpp"

namespace autonav_localization
{

/// Yaw of a quaternion, assuming negligible roll and pitch (true for a ground robot).
double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q);

/// Quaternion for a pure yaw rotation about +z.
geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw);

/// Project a 3D pose onto SE(2) by dropping z, roll and pitch.
autonav::Pose2D poseFromMsg(const geometry_msgs::msg::Pose & msg);

/// Lift an SE(2) pose back to a 3D pose at z = 0.
geometry_msgs::msg::Pose poseToMsg(const autonav::Pose2D & pose);

/// Row/column indices of (x, y, yaw) inside a flattened 6x6 ROS covariance:
/// the message orders the axes [x, y, z, roll, pitch, yaw], so yaw is index 5.
constexpr int kCovarianceAxis[3] = {0, 1, 5};

/// Scatter a 3x3 [x, y, theta] covariance into a flattened 6x6 ROS covariance.
/// Untouched diagonal entries (z, roll, pitch) are left at `unused_variance` so RViz
/// does not draw an infinitely flat ellipsoid.
void covarianceToMsg(
  const Eigen::Matrix3d & cov, std::array<double, 36> & msg, double unused_variance = 1e-9);

/// Gather the [x, y, theta] block out of a flattened 6x6 ROS covariance.
Eigen::Matrix3d covarianceFromMsg(const std::array<double, 36> & msg);

/// Copy a LaserScan into the core's scan type. NaN and out-of-range returns are
/// preserved verbatim: the likelihood-field sensor model is what decides to skip them.
autonav::LaserScan2D scanFromMsg(const sensor_msgs::msg::LaserScan & msg);

/// Convert a nav_msgs/OccupancyGrid into the core grid. Rotated maps are not supported
/// (the core assumes map yaw == 0) and raise std::invalid_argument.
autonav::OccupancyGrid gridFromMsg(const nav_msgs::msg::OccupancyGrid & msg);

/// Convert a core grid into a nav_msgs/OccupancyGrid with the given frame.
nav_msgs::msg::OccupancyGrid gridToMsg(
  const autonav::OccupancyGrid & grid, const std::string & frame_id);

}  // namespace autonav_localization
