#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "autonav_core/particle_filter.hpp"
#include "test_utils.hpp"

using autonav::LaserScan2D;
using autonav::ParticleFilter;
using autonav::ParticleFilterConfig;
using autonav::Pose2D;
using autonav::kPi;
using autonav::test::Segment;
using autonav::test::SimulatedRobot;

namespace
{

constexpr double kDt = 0.1;
constexpr int kBeams = 360;
constexpr double kRangeMax = 10.0;
constexpr double kRangeNoise = 0.02;
const Pose2D kLaserInBase{0.1, 0.0, 0.0};  // scanner mounted 10 cm ahead of the base

/// East along y = 1, turn left, north along x = 5, turn right, east along y = 4.5.
std::vector<Segment> standardTrajectory()
{
  const double quarter_turn_rate = (kPi / 2) / (16 * kDt);
  return {
    {0.5, 0.0, 80},
    {0.0, quarter_turn_rate, 16},
    {0.5, 0.0, 70},
    {0.0, -quarter_turn_rate, 16},
    {0.5, 0.0, 80},
  };
}

struct Errors
{
  double position{0.0};
  double heading{0.0};
};

Errors errorsBetween(const Pose2D & estimate, const Pose2D & truth)
{
  return {std::hypot(estimate.x - truth.x, estimate.y - truth.y),
    std::abs(autonav::angleDiff(estimate.theta, truth.theta))};
}

/// One full filter cycle: predict with odometry, weight with the scan, estimate, resample.
Pose2D filterStep(ParticleFilter & pf, SimulatedRobot & robot, double v, double w)
{
  const Pose2D odom_before = robot.odom();
  robot.step(v, w, kDt);
  pf.predict(odom_before, robot.odom());
  const Pose2D laser_pose = autonav::compose(robot.truth(), kLaserInBase);
  const LaserScan2D scan =
    autonav::test::simulateScan(pf.map(), laser_pose, kBeams, kRangeMax, kRangeNoise, robot.rng());
  pf.update(scan, kLaserInBase);
  const Pose2D estimate = pf.estimate();
  pf.resampleIfNeeded();
  return estimate;
}

}  // namespace

TEST(ParticleFilter, InitialWeightsAreUniformAndNoResampleNeeded)
{
  ParticleFilterConfig cfg;
  cfg.min_particles = cfg.max_particles = 200;  // fixed size
  ParticleFilter pf(cfg, autonav::test::makeTestMap());
  pf.initializeGaussian({2.0, 2.0, 0.0}, 0.1, 0.1);
  EXPECT_NEAR(pf.effectiveSampleSize(), 200.0, 1e-6);
  EXPECT_FALSE(pf.resampleIfNeeded());
}

TEST(ParticleFilter, MotionModelAppliesOdometryInEachParticlesFrame)
{
  ParticleFilterConfig cfg;
  cfg.min_particles = cfg.max_particles = 10;
  cfg.alpha1 = cfg.alpha2 = cfg.alpha3 = cfg.alpha4 = 0.0;  // noise-free
  ParticleFilter pf(cfg, autonav::test::makeTestMap());
  pf.initializeGaussian({2.0, 2.0, kPi / 2}, 0.0, 0.0);
  // Odometry frame says "1 m forward" while facing +x; the particle faces +y.
  pf.predict({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0});
  for (const auto & p : pf.particles()) {
    EXPECT_NEAR(p.pose.x, 2.0, 1e-9);
    EXPECT_NEAR(p.pose.y, 3.0, 1e-9);
    EXPECT_NEAR(p.pose.theta, kPi / 2, 1e-9);
  }
}

TEST(ParticleFilter, ReversingDoesNotInjectHalfTurnOfNoise)
{
  ParticleFilterConfig cfg;
  cfg.min_particles = cfg.max_particles = 500;
  ParticleFilter pf(cfg, autonav::test::makeTestMap());
  pf.initializeGaussian({5.0, 4.0, 0.0}, 0.0, 0.0);
  pf.predict({0.0, 0.0, 0.0}, {-0.1, 0.0, 0.0});  // 10 cm straight backwards
  const auto cov = pf.covariance();
  EXPECT_LT(std::sqrt(cov(2, 2)), 0.1);  // heading spread stays small
  EXPECT_NEAR(pf.estimate().x, 4.9, 0.02);
}

TEST(ParticleFilter, ObstacleDistanceUsesLikelihoodField)
{
  ParticleFilterConfig cfg;
  cfg.max_obstacle_distance = 2.0;
  ParticleFilter pf(cfg, autonav::test::makeTestMap());
  // Point 0.5 m west of the box that starts at x = 3.0.
  EXPECT_NEAR(pf.obstacleDistance(2.475, 3.0), 0.5, 0.06);
  EXPECT_DOUBLE_EQ(pf.obstacleDistance(-5.0, -5.0), 2.0);  // outside map -> capped
}

TEST(ParticleFilter, TracksRobotAlongTrajectory)
{
  ParticleFilterConfig cfg;
  cfg.min_particles = 300;
  cfg.max_particles = 2000;
  ParticleFilter pf(cfg, autonav::test::makeTestMap());
  SimulatedRobot robot({1.0, 1.0, 0.0}, 11);
  pf.initializeGaussian({1.2, 0.85, 0.1}, 0.2, 0.1);  // rough initial guess

  double worst_after_warmup = 0.0;
  int step = 0;
  Errors last;
  for (const auto & seg : standardTrajectory()) {
    for (int k = 0; k < seg.steps; ++k, ++step) {
      last = errorsBetween(filterStep(pf, robot, seg.v, seg.w), robot.truth());
      if (step > 20) {
        worst_after_warmup = std::max(worst_after_warmup, last.position);
      }
    }
  }
  EXPECT_LT(last.position, 0.10);
  EXPECT_LT(last.heading, 0.05);
  EXPECT_LT(worst_after_warmup, 0.25);

  // Sanity check that the test is meaningful: odometry alone has drifted much further.
  EXPECT_GT(errorsBetween(robot.odom(), robot.truth()).position, 2.0 * last.position);
}

TEST(ParticleFilter, KldSampleCountGrowsWithPosteriorSpread)
{
  ParticleFilterConfig cfg;  // kld_err 0.05, kld_z 2.326, min 500
  ParticleFilter pf(cfg, autonav::test::makeTestMap());
  EXPECT_EQ(pf.kldSampleCount(1), cfg.min_particles);
  // k = 100 bins: (99 / 0.1) * (1 - b + sqrt(b) z)^3 with b = 2 / (9 * 99)  ->  1347
  EXPECT_NEAR(static_cast<double>(pf.kldSampleCount(100)), 1347.0, 1.0);
  EXPECT_LT(pf.kldSampleCount(100), pf.kldSampleCount(1000));
}

TEST(ParticleFilter, GlobalLocalizationFromUniformPrior)
{
  ParticleFilterConfig cfg;  // adaptive: 500 .. 8000 particles
  ParticleFilter pf(cfg, autonav::test::makeTestMap());
  SimulatedRobot robot({1.0, 1.0, 0.0}, 5);
  pf.initializeUniform();  // "I have no idea where I am"
  EXPECT_EQ(pf.particles().size(), cfg.max_particles);

  Errors last;
  for (const auto & seg : standardTrajectory()) {
    for (int k = 0; k < seg.steps; ++k) {
      last = errorsBetween(filterStep(pf, robot, seg.v, seg.w), robot.truth());
    }
  }
  EXPECT_LT(last.position, 0.15);
  EXPECT_LT(last.heading, 0.05);
  // KLD-sampling shrank the particle set once the posterior became unimodal.
  EXPECT_LT(pf.particles().size(), 1500u);
}

TEST(ParticleFilter, RecoversFromKidnapping)
{
  ParticleFilterConfig cfg;  // adaptive: 500 .. 8000 particles
  ParticleFilter pf(cfg, autonav::test::makeTestMap());
  SimulatedRobot robot({1.0, 1.0, 0.0}, 9);
  pf.initializeGaussian(robot.truth(), 0.05, 0.05);

  // Phase 1: normal tracking builds up the long-term likelihood average.
  for (int k = 0; k < 40; ++k) {
    filterStep(pf, robot, 0.5, 0.0);
  }
  // Phase 2: carry the robot somewhere else without telling the filter.
  robot.teleport({1.0, 4.5, 0.0});
  Errors last;
  for (int k = 0; k < 150; ++k) {
    last = errorsBetween(filterStep(pf, robot, 0.5, 0.0), robot.truth());
  }
  EXPECT_LT(last.position, 0.3);
  EXPECT_LT(last.heading, 0.1);
}
