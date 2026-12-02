#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>

#include "autonav_nav2_plugins/conversions.hpp"

using autonav::Point2D;
using autonav::Pose2D;
using namespace autonav_nav2_plugins;  // NOLINT(build/namespaces)

namespace
{

/// Build a straight path along +x in the given frame, one pose every `step` metres.
nav_msgs::msg::Path straightPath(double x0, double y0, double step, int count)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (int i = 0; i < count; ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = x0 + i * step;
    pose.pose.position.y = y0;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  return path;
}

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

// ------------------------------------------------------------------ cell <-> world

TEST(CellToWorld, IntegerCellMapsToItsCentre)
{
  const GridGeometry g{0.05, -0.5, -0.5};
  // Cell (0, 0)'s centre is half a cell inside the origin corner.
  const auto c0 = cellToWorld(g, {0.0, 0.0});
  EXPECT_NEAR(c0.x, -0.475, 1e-12);
  EXPECT_NEAR(c0.y, -0.475, 1e-12);

  const auto c = cellToWorld(g, {10.0, 4.0});
  EXPECT_NEAR(c.x, -0.5 + 10.5 * 0.05, 1e-12);
  EXPECT_NEAR(c.y, -0.5 + 4.5 * 0.05, 1e-12);
}

TEST(CellToWorld, RoundTripsThroughWorldToCell)
{
  const GridGeometry g{0.05, -0.5, 1.25};
  for (const auto & cell : {Point2D{0.0, 0.0}, Point2D{3.5, 7.25}, Point2D{120.0, 99.0}}) {
    const auto back = worldToCell(g, cellToWorld(g, cell));
    EXPECT_NEAR(back.x, cell.x, 1e-9);
    EXPECT_NEAR(back.y, cell.y, 1e-9);
  }
}

// ------------------------------------------------------------------ buildPath

TEST(BuildPath, HeadingsPointAtTheNextPoint)
{
  const GridGeometry g{0.1, 0.0, 0.0};
  // An L: two cells east, then two cells north.
  const std::vector<Point2D> cells{{0, 0}, {1, 0}, {2, 0}, {2, 1}, {2, 2}};
  const auto path = buildPath(cells, g, "map", builtin_interfaces::msg::Time(), 1.5);

  ASSERT_EQ(path.poses.size(), 5u);
  EXPECT_EQ(path.header.frame_id, "map");
  EXPECT_NEAR(yawOf(path.poses[0].pose.orientation), 0.0, 1e-9);           // heading east
  EXPECT_NEAR(yawOf(path.poses[1].pose.orientation), 0.0, 1e-9);
  EXPECT_NEAR(yawOf(path.poses[2].pose.orientation), autonav::kPi / 2, 1e-9);  // turning north
  EXPECT_NEAR(yawOf(path.poses[3].pose.orientation), autonav::kPi / 2, 1e-9);
  // The last pose takes the goal's own orientation; geometry cannot imply it.
  EXPECT_NEAR(yawOf(path.poses.back().pose.orientation), 1.5, 1e-9);
}

TEST(BuildPath, PositionsAreCellCentresInWorldMetres)
{
  const GridGeometry g{0.5, -1.0, 2.0};
  const auto path = buildPath({{0, 0}, {1, 1}}, g, "map", builtin_interfaces::msg::Time(), 0.0);
  ASSERT_EQ(path.poses.size(), 2u);
  EXPECT_NEAR(path.poses[0].pose.position.x, -0.75, 1e-12);
  EXPECT_NEAR(path.poses[0].pose.position.y, 2.25, 1e-12);
  EXPECT_NEAR(path.poses[1].pose.position.x, -0.25, 1e-12);
  EXPECT_NEAR(path.poses[1].pose.position.y, 2.75, 1e-12);
  EXPECT_DOUBLE_EQ(path.poses[0].pose.position.z, 0.0);
}

TEST(BuildPath, DuplicatePointsDoNotProduceAGarbageHeading)
{
  // atan2(0, 0) is 0, which would silently snap the heading to east mid-path.
  const GridGeometry g{0.1, 0.0, 0.0};
  const std::vector<Point2D> cells{{0, 0}, {0, 1}, {0, 1}, {0, 2}};
  const auto path = buildPath(cells, g, "map", builtin_interfaces::msg::Time(), 0.0);
  ASSERT_EQ(path.poses.size(), 4u);
  // Pose 1 duplicates pose 2, so it inherits the previous heading (north) rather than east.
  EXPECT_NEAR(yawOf(path.poses[1].pose.orientation), autonav::kPi / 2, 1e-9);
}

TEST(BuildPath, EmptyInputGivesAnEmptyPathNotACrash)
{
  const auto path = buildPath({}, GridGeometry{}, "map", builtin_interfaces::msg::Time(), 0.0);
  EXPECT_TRUE(path.poses.empty());
  EXPECT_EQ(path.header.frame_id, "map");
}

// ------------------------------------------------------------------ plan -> robot frame

TEST(TransformPlan, PutsTheRobotAtTheOriginFacingAlongTheePath)
{
  const auto plan = straightPath(0.0, 0.0, 1.0, 5);   // (0,0) .. (4,0)
  // Robot sitting on the 3rd pose, rotated 90 degrees.
  const Pose2D robot{2.0, 0.0, autonav::kPi / 2};
  const auto local = transformPlanToRobotFrame(plan, robot);

  ASSERT_EQ(local.size(), 3u);                         // poses at x = 2, 3, 4
  EXPECT_NEAR(local[0].x, 0.0, 1e-9);
  EXPECT_NEAR(local[0].y, 0.0, 1e-9);
  // The path runs east while the robot faces north, so it appears to the robot's right.
  EXPECT_NEAR(local[1].x, 0.0, 1e-9);
  EXPECT_NEAR(local[1].y, -1.0, 1e-9);
  EXPECT_NEAR(local[2].y, -2.0, 1e-9);
}

TEST(TransformPlan, DropsThePathAlreadyBehindTheRobot)
{
  const auto plan = straightPath(0.0, 0.0, 0.5, 11);   // (0,0) .. (5,0)
  const Pose2D robot{3.0, 0.0, 0.0};
  const auto local = transformPlanToRobotFrame(plan, robot);

  // Only the poses from x = 3.0 onwards survive, and the first is at the robot.
  ASSERT_EQ(local.size(), 5u);
  EXPECT_NEAR(local.front().x, 0.0, 1e-9);
  EXPECT_NEAR(local.back().x, 2.0, 1e-9);
  // Nothing behind the robot: a lookahead circle must not latch onto a passed point.
  for (const auto & p : local) {
    EXPECT_GE(p.x, -1e-9);
  }
}

TEST(TransformPlan, KeepBehindRetainsContextBeforeTheRobot)
{
  const auto plan = straightPath(0.0, 0.0, 0.5, 11);
  const Pose2D robot{3.0, 0.0, 0.0};
  const auto local = transformPlanToRobotFrame(plan, robot, 1.0);

  // 1.0 m of path before the nearest pose is retained, i.e. two extra 0.5 m steps.
  ASSERT_EQ(local.size(), 7u);
  EXPECT_NEAR(local.front().x, -1.0, 1e-9);
}

TEST(TransformPlan, HandlesAPathThatDoublesBack)
{
  // Out to x = 2 then back to x = 0. The robot is on the return leg at x = 1.
  nav_msgs::msg::Path plan;
  plan.header.frame_id = "map";
  for (const double x : {0.0, 1.0, 2.0, 1.0, 0.0}) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = x;
    pose.pose.orientation.w = 1.0;
    plan.poses.push_back(pose);
  }
  // Nudged towards the return leg so the nearest pose is unambiguous.
  const Pose2D robot{1.0, -0.01, 0.0};
  const auto local = transformPlanToRobotFrame(plan, robot);

  // findClosestPoseIndex takes the first of the two equidistant poses (index 1), so the
  // robot is told to continue outwards. This is the documented tie-break, not an accident:
  // with no progress tracking, position alone cannot say which leg the robot is on.
  ASSERT_FALSE(local.empty());
  EXPECT_EQ(local.size(), 4u);
}

TEST(TransformPlan, EmptyPlanGivesEmptyOutput)
{
  nav_msgs::msg::Path plan;
  EXPECT_TRUE(transformPlanToRobotFrame(plan, Pose2D{}).empty());
}

TEST(FindClosestPoseIndex, PicksTheNearestAndIsSafeOnAnEmptyPlan)
{
  const auto plan = straightPath(0.0, 0.0, 1.0, 4);
  EXPECT_EQ(findClosestPoseIndex(plan, Pose2D{0.1, 0.0, 0.0}), 0u);
  EXPECT_EQ(findClosestPoseIndex(plan, Pose2D{2.4, 0.5, 0.0}), 2u);
  EXPECT_EQ(findClosestPoseIndex(plan, Pose2D{99.0, 0.0, 0.0}), 3u);
  EXPECT_EQ(findClosestPoseIndex(nav_msgs::msg::Path{}, Pose2D{}), 0u);
}
