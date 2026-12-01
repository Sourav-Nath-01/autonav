// Shared helpers for the unit tests: a known map and a simulated robot with odometry + LiDAR.
#pragma once

#include <cstdint>
#include <limits>
#include <random>
#include <vector>

#include "autonav_core/geometry.hpp"
#include "autonav_core/occupancy_grid.hpp"
#include "autonav_core/particle_filter.hpp"

namespace autonav::test
{

/// 12 m x 8 m room at 5 cm resolution with deliberately asymmetric obstacles,
/// so that global localization has a unique answer.
inline OccupancyGrid makeTestMap()
{
  OccupancyGrid map(240, 160, 0.05, 0.0, 0.0, OccupancyGrid::kFree);
  const auto occ = OccupancyGrid::kOccupied;
  map.fillRect(0.0, 0.0, 12.0, 0.1, occ);    // south wall
  map.fillRect(0.0, 7.9, 12.0, 8.0, occ);    // north wall
  map.fillRect(0.0, 0.0, 0.1, 8.0, occ);     // west wall
  map.fillRect(11.9, 0.0, 12.0, 8.0, occ);   // east wall
  map.fillRect(3.0, 2.5, 4.0, 3.5, occ);     // box
  map.fillRect(6.0, 0.1, 6.2, 3.0, occ);     // partial wall from the south
  map.fillRect(8.0, 5.0, 10.0, 5.6, occ);    // long box
  map.fillRect(2.0, 6.0, 2.3, 6.3, occ);     // pillar
  map.fillRect(9.5, 1.5, 10.5, 2.0, occ);    // small box
  return map;
}

/// 360 degree LiDAR. Beams with no return are reported as +inf (REP 117).
inline LaserScan2D simulateScan(
  const OccupancyGrid & map, const Pose2D & laser_pose, int beams, double range_max,
  double noise_std, std::mt19937 & rng)
{
  LaserScan2D scan;
  scan.angle_min = -kPi;
  scan.angle_increment = kTwoPi / beams;
  scan.range_min = 0.1;
  scan.range_max = range_max;
  std::normal_distribution<double> noise(0.0, noise_std);
  for (int i = 0; i < beams; ++i) {
    const double a = scan.angle_min + i * scan.angle_increment;
    double r = map.raycast({laser_pose.x, laser_pose.y, laser_pose.theta + a}, range_max);
    if (r >= range_max) {
      scan.ranges.push_back(std::numeric_limits<float>::infinity());
    } else {
      r += noise(rng);
      scan.ranges.push_back(static_cast<float>(r));
    }
  }
  return scan;
}

/// One segment of a scripted drive: constant (v, w) for `steps` time steps.
struct Segment
{
  double v;
  double w;
  int steps;
};

/// Ground-truth robot plus a wheel-odometry estimate that drifts like a real one.
class SimulatedRobot
{
public:
  SimulatedRobot(const Pose2D & start, std::uint32_t seed)
  : truth_(start), odom_(start), rng_(seed) {}

  void step(double v, double w, double dt)
  {
    const Pose2D delta{v * dt, 0.0, w * dt};
    truth_ = compose(truth_, delta);
    // 3 % multiplicative error plus small additive noise per step.
    std::normal_distribution<double> scale(1.0, 0.03);
    std::normal_distribution<double> small(0.0, 0.002);
    const Pose2D noisy{delta.x * scale(rng_) + small(rng_), small(rng_),
      delta.theta * scale(rng_) + small(rng_)};
    odom_ = compose(odom_, noisy);
  }

  void teleport(const Pose2D & pose) {truth_ = pose;}

  const Pose2D & truth() const {return truth_;}
  const Pose2D & odom() const {return odom_;}
  std::mt19937 & rng() {return rng_;}

private:
  Pose2D truth_;
  Pose2D odom_;
  std::mt19937 rng_;
};

}  // namespace autonav::test
