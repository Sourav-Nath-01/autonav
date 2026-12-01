#include <gtest/gtest.h>

#include "autonav_core/geometry.hpp"

using autonav::Pose2D;
using autonav::kPi;

TEST(Geometry, NormalizeAngleWrapsToHalfOpenInterval)
{
  EXPECT_NEAR(autonav::normalizeAngle(0.0), 0.0, 1e-12);
  EXPECT_NEAR(autonav::normalizeAngle(kPi), kPi, 1e-12);
  EXPECT_NEAR(autonav::normalizeAngle(-kPi), kPi, 1e-12);  // (-pi, pi]
  EXPECT_NEAR(autonav::normalizeAngle(1.5 * kPi), -0.5 * kPi, 1e-12);
  EXPECT_NEAR(autonav::normalizeAngle(-1.5 * kPi), 0.5 * kPi, 1e-12);
  EXPECT_NEAR(autonav::normalizeAngle(10.0 * kPi + 0.1), 0.1, 1e-9);
}

TEST(Geometry, AngleDiffTakesShortestWay)
{
  EXPECT_NEAR(autonav::angleDiff(kPi - 0.1, -kPi + 0.1), -0.2, 1e-12);
  EXPECT_NEAR(autonav::angleDiff(-kPi + 0.1, kPi - 0.1), 0.2, 1e-12);
}

TEST(Geometry, ComposeWithInverseIsIdentity)
{
  const Pose2D p{1.5, -2.0, 0.7};
  const Pose2D id = autonav::compose(p, autonav::inverse(p));
  EXPECT_NEAR(id.x, 0.0, 1e-12);
  EXPECT_NEAR(id.y, 0.0, 1e-12);
  EXPECT_NEAR(id.theta, 0.0, 1e-12);
}

TEST(Geometry, ComposeAppliesMotionInLocalFrame)
{
  // Robot facing +y moves 1 m "forward" in its own frame -> +1 in world y.
  const Pose2D robot{2.0, 3.0, kPi / 2};
  const Pose2D moved = autonav::compose(robot, {1.0, 0.0, 0.0});
  EXPECT_NEAR(moved.x, 2.0, 1e-12);
  EXPECT_NEAR(moved.y, 4.0, 1e-12);
  EXPECT_NEAR(moved.theta, kPi / 2, 1e-12);
}

TEST(Geometry, BetweenRecoversRelativePose)
{
  const Pose2D a{1.0, 2.0, 0.3};
  const Pose2D rel{0.5, -0.2, 0.4};
  const Pose2D b = autonav::compose(a, rel);
  const Pose2D back = autonav::between(a, b);
  EXPECT_NEAR(back.x, rel.x, 1e-12);
  EXPECT_NEAR(back.y, rel.y, 1e-12);
  EXPECT_NEAR(back.theta, rel.theta, 1e-12);
}

TEST(Geometry, TransformPoint)
{
  const auto p = autonav::transformPoint({1.0, 1.0, kPi / 2}, {1.0, 0.0});
  EXPECT_NEAR(p.x, 1.0, 1e-12);
  EXPECT_NEAR(p.y, 2.0, 1e-12);
}
