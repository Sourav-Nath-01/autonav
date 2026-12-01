#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "autonav_core/pure_pursuit.hpp"

using autonav::Point2D;
using autonav::Pose2D;
using autonav::PurePursuit;
using autonav::PurePursuitConfig;
using autonav::kPi;

namespace
{

std::vector<Point2D> straightPath(double length, double spacing = 0.05)
{
  std::vector<Point2D> path;
  for (double x = 0.0; x <= length + 1e-9; x += spacing) {
    path.push_back({x, 0.0});
  }
  return path;
}

}  // namespace

TEST(PurePursuit, LookaheadScalesWithSpeedAndIsClamped)
{
  PurePursuitConfig cfg;  // time 1.5 s, clamp [0.3, 0.9]
  const PurePursuit pp(cfg);
  EXPECT_DOUBLE_EQ(pp.lookaheadDistance(0.0), 0.3);
  EXPECT_DOUBLE_EQ(pp.lookaheadDistance(0.4), 0.6);
  EXPECT_DOUBLE_EQ(pp.lookaheadDistance(2.0), 0.9);
  EXPECT_DOUBLE_EQ(pp.lookaheadDistance(-0.4), 0.6);
}

TEST(PurePursuit, LookaheadPointIsInterpolatedOnCircle)
{
  const std::vector<Point2D> path{{0.0, 0.0}, {0.5, 0.0}, {1.0, 0.0}};
  const Point2D p = PurePursuit::findLookaheadPoint(path, 0.75);
  EXPECT_NEAR(p.x, 0.75, 1e-12);
  EXPECT_NEAR(p.y, 0.0, 1e-12);

  // Diagonal segment: the point must lie exactly on the circle of radius L.
  const std::vector<Point2D> diag{{0.1, 0.0}, {1.0, 1.0}};
  const Point2D q = PurePursuit::findLookaheadPoint(diag, 0.8);
  EXPECT_NEAR(std::hypot(q.x, q.y), 0.8, 1e-9);
}

TEST(PurePursuit, ShortPathReturnsLastPoint)
{
  const std::vector<Point2D> path{{0.0, 0.0}, {0.1, 0.05}};
  const Point2D p = PurePursuit::findLookaheadPoint(path, 1.0);
  EXPECT_DOUBLE_EQ(p.x, 0.1);
  EXPECT_DOUBLE_EQ(p.y, 0.05);
}

TEST(PurePursuit, StraightPathDrivesStraightAtCruiseSpeed)
{
  const PurePursuit pp;
  const auto out = pp.computeCommand(straightPath(3.0), 0.4);
  EXPECT_NEAR(out.cmd.linear, pp.config().desired_linear_vel, 1e-9);
  EXPECT_NEAR(out.cmd.angular, 0.0, 1e-9);
  EXPECT_FALSE(out.rotating_in_place);
}

TEST(PurePursuit, CurvatureMatchesArcGeometry)
{
  // Lookahead point (0.6, 0.2): k = 2y / (x^2 + y^2) = 0.4 / 0.4 = 1.0 (left turn).
  const std::vector<Point2D> path{{0.6, 0.2}, {1.2, 0.8}};
  PurePursuitConfig cfg;
  cfg.min_lookahead_dist = cfg.max_lookahead_dist = std::hypot(0.6, 0.2);
  cfg.curvature_slowdown_radius = 0.0;  // isolate the geometry
  cfg.approach_slowdown_dist = 0.0;
  const auto out = PurePursuit(cfg).computeCommand(path, 0.0);
  EXPECT_NEAR(out.curvature, 1.0, 1e-9);
  EXPECT_NEAR(out.cmd.angular, out.cmd.linear * 1.0, 1e-9);
  EXPECT_GT(out.cmd.angular, 0.0);
}

TEST(PurePursuit, RotatesInPlaceWhenPathIsBehind)
{
  const std::vector<Point2D> path{{-0.5, 0.1}, {-1.0, 0.2}, {-1.5, 0.3}};
  const auto out = PurePursuit().computeCommand(path, 0.0);
  EXPECT_TRUE(out.rotating_in_place);
  EXPECT_DOUBLE_EQ(out.cmd.linear, 0.0);
  EXPECT_GT(out.cmd.angular, 0.0);  // target is behind-left -> turn left
}

TEST(PurePursuit, SlowsDownWhenApproachingGoal)
{
  const PurePursuit pp;  // approach_slowdown_dist = 0.6, cruise 0.4
  const auto out = pp.computeCommand(straightPath(0.3), 0.2);
  EXPECT_NEAR(out.cmd.linear, 0.4 * 0.3 / 0.6, 1e-6);
}

TEST(PurePursuit, SlowsDownInTightTurns)
{
  PurePursuitConfig cfg;
  cfg.approach_slowdown_dist = 0.0;
  const PurePursuit pp(cfg);
  // Quarter circle of radius 0.4 m turning left.
  std::vector<Point2D> arc;
  for (int i = 0; i <= 40; ++i) {
    const double a = (kPi / 2) * i / 40.0;
    arc.push_back({0.4 * std::sin(a), 0.4 - 0.4 * std::cos(a)});
  }
  const auto out = pp.computeCommand(arc, 0.0);
  EXPECT_LT(out.cmd.linear, cfg.desired_linear_vel);
  EXPECT_GT(out.cmd.angular, 0.0);
}

TEST(PurePursuit, AngularSaturationKeepsTheSameArc)
{
  PurePursuitConfig cfg;
  cfg.max_angular_vel = 0.5;
  cfg.curvature_slowdown_radius = 0.0;
  cfg.approach_slowdown_dist = 0.0;
  const std::vector<Point2D> path{{0.3, 0.2}, {0.5, 0.6}};  // k = 2*0.2 / 0.13 ~ 3.1 1/m
  const auto out = PurePursuit(cfg).computeCommand(path, 0.0);
  ASSERT_FALSE(out.rotating_in_place);
  EXPECT_NEAR(std::abs(out.cmd.angular), 0.5, 1e-9);
  EXPECT_NEAR(out.cmd.angular / out.cmd.linear, out.curvature, 1e-9);
}

// Closed loop: a simulated unicycle follows an S-shaped path using only this controller.
TEST(PurePursuit, ClosedLoopTracksSCurve)
{
  std::vector<Point2D> world_path;
  for (double x = 0.0; x <= 6.0; x += 0.05) {
    world_path.push_back({x, 0.8 * std::sin(x * kPi / 3.0)});
  }
  const PurePursuit pp;
  Pose2D robot{0.0, 0.0, std::atan2(0.8 * kPi / 3.0, 1.0)};  // start aligned with the path
  double speed = 0.0;
  double max_cross_track = 0.0;
  std::size_t closest = 0;
  const double dt = 0.05;

  for (int k = 0; k < 2000; ++k) {
    // Prune: advance the closest-point index monotonically (what the Nav2 plugin does too).
    while (closest + 1 < world_path.size() &&
      autonav::distance(world_path[closest + 1], {robot.x, robot.y}) <=
      autonav::distance(world_path[closest], {robot.x, robot.y}))
    {
      ++closest;
    }
    max_cross_track = std::max(
      max_cross_track, autonav::distance(world_path[closest], {robot.x, robot.y}));
    if (autonav::distance(world_path.back(), {robot.x, robot.y}) < 0.05) {
      break;
    }

    std::vector<Point2D> local;
    const Pose2D inv = autonav::inverse(robot);
    for (std::size_t i = closest; i < world_path.size(); ++i) {
      local.push_back(autonav::transformPoint(inv, world_path[i]));
    }
    const auto out = pp.computeCommand(local, speed);
    speed = out.cmd.linear;
    robot = autonav::compose(robot, {out.cmd.linear * dt, 0.0, out.cmd.angular * dt});
  }

  EXPECT_LT(autonav::distance(world_path.back(), {robot.x, robot.y}), 0.05);
  EXPECT_LT(max_cross_track, 0.10);
}
