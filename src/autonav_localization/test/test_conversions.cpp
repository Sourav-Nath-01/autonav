#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "autonav_localization/conversions.hpp"

using autonav::kPi;
using autonav::Pose2D;
using namespace autonav_localization;  // NOLINT(build/namespaces)

TEST(Conversions, YawRoundTripsThroughQuaternion)
{
  for (const double yaw : {-3.0, -kPi / 2, -0.4, 0.0, 0.7, kPi / 2, 3.0}) {
    EXPECT_NEAR(yawFromQuaternion(quaternionFromYaw(yaw)), yaw, 1e-12) << "yaw = " << yaw;
  }
}

TEST(Conversions, YawFromQuaternionWrapsAtPi)
{
  // +pi and -pi are the same rotation; atan2 resolves the quaternion for -pi to +pi.
  EXPECT_NEAR(std::abs(yawFromQuaternion(quaternionFromYaw(kPi))), kPi, 1e-12);
}

TEST(Conversions, YawIgnoresRollAndPitch)
{
  // A ground robot tilting on a ramp must not change the reported heading much.
  geometry_msgs::msg::Quaternion q;
  const double yaw = 0.6;
  const double pitch = 0.05;
  // ZYX composition of yaw then pitch.
  q.w = std::cos(yaw / 2) * std::cos(pitch / 2);
  q.x = -std::sin(yaw / 2) * std::sin(pitch / 2);
  q.y = std::cos(yaw / 2) * std::sin(pitch / 2);
  q.z = std::sin(yaw / 2) * std::cos(pitch / 2);
  EXPECT_NEAR(yawFromQuaternion(q), yaw, 1e-3);
}

TEST(Conversions, PoseRoundTrip)
{
  const Pose2D pose{1.25, -3.5, 0.75};
  const auto back = poseFromMsg(poseToMsg(pose));
  EXPECT_NEAR(back.x, pose.x, 1e-12);
  EXPECT_NEAR(back.y, pose.y, 1e-12);
  EXPECT_NEAR(back.theta, pose.theta, 1e-12);
  EXPECT_DOUBLE_EQ(poseToMsg(pose).position.z, 0.0);
}

TEST(Conversions, CovarianceLandsOnTheRosAxisIndices)
{
  Eigen::Matrix3d cov;
  cov << 1.0, 2.0, 3.0,
    2.0, 4.0, 5.0,
    3.0, 5.0, 6.0;

  std::array<double, 36> msg{};
  covarianceToMsg(cov, msg);

  // ROS orders the axes [x, y, z, roll, pitch, yaw], so theta is index 5.
  EXPECT_DOUBLE_EQ(msg[0], 1.0);   // (x, x)
  EXPECT_DOUBLE_EQ(msg[1], 2.0);   // (x, y)
  EXPECT_DOUBLE_EQ(msg[5], 3.0);   // (x, yaw)
  EXPECT_DOUBLE_EQ(msg[7], 4.0);   // (y, y)
  EXPECT_DOUBLE_EQ(msg[11], 5.0);  // (y, yaw)
  EXPECT_DOUBLE_EQ(msg[35], 6.0);  // (yaw, yaw)
  // z / roll / pitch carry a placeholder variance, not zero.
  EXPECT_GT(msg[14], 0.0);
  EXPECT_GT(msg[21], 0.0);
  EXPECT_GT(msg[28], 0.0);

  EXPECT_TRUE(covarianceFromMsg(msg).isApprox(cov, 1e-12));
}

TEST(Conversions, ScanCopiesGeometryAndRanges)
{
  sensor_msgs::msg::LaserScan msg;
  msg.angle_min = -kPi;
  msg.angle_increment = 2 * kPi / 360;
  msg.range_min = 0.12f;
  msg.range_max = 12.0f;
  msg.ranges = {1.0f, 2.0f, std::numeric_limits<float>::infinity()};

  const auto scan = scanFromMsg(msg);
  EXPECT_DOUBLE_EQ(scan.angle_min, msg.angle_min);
  EXPECT_DOUBLE_EQ(scan.angle_increment, msg.angle_increment);
  EXPECT_NEAR(scan.range_min, 0.12, 1e-6);
  EXPECT_NEAR(scan.range_max, 12.0, 1e-6);
  ASSERT_EQ(scan.ranges.size(), 3u);
  // Invalid returns must survive the copy: the sensor model, not the converter, drops them.
  EXPECT_TRUE(std::isinf(scan.ranges[2]));
}

TEST(Conversions, GridRoundTripPreservesEveryCell)
{
  autonav::OccupancyGrid grid(7, 5, 0.1, -0.35, 1.0);
  grid.set(0, 0, autonav::OccupancyGrid::kOccupied);
  grid.set(6, 4, autonav::OccupancyGrid::kUnknown);
  grid.set(3, 2, 42);

  const auto back = gridFromMsg(gridToMsg(grid, "map"));
  ASSERT_EQ(back.width(), grid.width());
  ASSERT_EQ(back.height(), grid.height());
  EXPECT_NEAR(back.resolution(), grid.resolution(), 1e-6);
  EXPECT_NEAR(back.originX(), grid.originX(), 1e-6);
  EXPECT_NEAR(back.originY(), grid.originY(), 1e-6);
  for (int my = 0; my < grid.height(); ++my) {
    for (int mx = 0; mx < grid.width(); ++mx) {
      ASSERT_EQ(back.at(mx, my), grid.at(mx, my)) << "cell (" << mx << ", " << my << ")";
    }
  }
}

TEST(Conversions, GridFromMsgRejectsARotatedMap)
{
  auto msg = gridToMsg(autonav::OccupancyGrid(4, 4, 0.1, 0.0, 0.0), "map");
  msg.info.origin.orientation = quaternionFromYaw(0.3);
  EXPECT_THROW(gridFromMsg(msg), std::invalid_argument);
}

TEST(Conversions, GridFromMsgRejectsAWrongSizedPayload)
{
  auto msg = gridToMsg(autonav::OccupancyGrid(4, 4, 0.1, 0.0, 0.0), "map");
  msg.data.pop_back();
  EXPECT_THROW(gridFromMsg(msg), std::invalid_argument);
}
