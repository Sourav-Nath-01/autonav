// Monte Carlo benchmark of the particle filter: runs each scenario over many random seeds and
// reports success rate, final error, particle count and per-update runtime.
//
//   ./pf_benchmark [num_seeds] [likelihood_exponent] [min_particles] [kld_err]
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "autonav_core/particle_filter.hpp"
#include "test_utils.hpp"

using autonav::ParticleFilter;
using autonav::ParticleFilterConfig;
using autonav::Pose2D;
using autonav::test::Segment;
using autonav::test::SimulatedRobot;

namespace
{

constexpr double kDt = 0.1;
const Pose2D kLaserInBase{0.1, 0.0, 0.0};

struct RunResult
{
  double position_error;
  double heading_error;
  std::size_t final_particles;
  double ms_per_step;
};

struct Runner
{
  ParticleFilter & pf;
  SimulatedRobot & robot;
  double total_ms{0.0};
  int steps{0};

  Pose2D step(double v, double w)
  {
    const Pose2D before = robot.odom();
    robot.step(v, w, kDt);
    const auto scan = autonav::test::simulateScan(
      pf.map(), autonav::compose(robot.truth(), kLaserInBase), 360, 10.0, 0.02, robot.rng());
    const auto t0 = std::chrono::steady_clock::now();
    pf.predict(before, robot.odom());
    pf.update(scan, kLaserInBase);
    const Pose2D estimate = pf.estimate();
    pf.resampleIfNeeded();
    total_ms += std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    ++steps;
    return estimate;
  }

  RunResult result(const Pose2D & estimate) const
  {
    return {std::hypot(estimate.x - robot.truth().x, estimate.y - robot.truth().y),
      std::abs(autonav::angleDiff(estimate.theta, robot.truth().theta)),
      pf.particles().size(), total_ms / steps};
  }
};

std::vector<Segment> trajectory()
{
  const double q = (autonav::kPi / 2) / (16 * kDt);
  return {{0.5, 0.0, 80}, {0.0, q, 16}, {0.5, 0.0, 70}, {0.0, -q, 16}, {0.5, 0.0, 80}};
}

RunResult runTracking(ParticleFilterConfig cfg, int seed)
{
  cfg.min_particles = 300;
  cfg.max_particles = 2000;
  ParticleFilter pf(cfg, autonav::test::makeTestMap());
  SimulatedRobot robot({1.0, 1.0, 0.0}, 1000 + seed);
  pf.initializeGaussian({1.2, 0.85, 0.1}, 0.2, 0.1);
  Runner r{pf, robot};
  Pose2D e;
  for (const auto & s : trajectory()) {
    for (int k = 0; k < s.steps; ++k) {
      e = r.step(s.v, s.w);
    }
  }
  return r.result(e);
}

RunResult runGlobal(ParticleFilterConfig cfg, int seed)
{
  ParticleFilter pf(cfg, autonav::test::makeTestMap());
  SimulatedRobot robot({1.0, 1.0, 0.0}, 2000 + seed);
  pf.initializeUniform();
  Runner r{pf, robot};
  Pose2D e;
  for (const auto & s : trajectory()) {
    for (int k = 0; k < s.steps; ++k) {
      e = r.step(s.v, s.w);
    }
  }
  return r.result(e);
}

RunResult runKidnap(ParticleFilterConfig cfg, int seed)
{
  ParticleFilter pf(cfg, autonav::test::makeTestMap());
  SimulatedRobot robot({1.0, 1.0, 0.0}, 3000 + seed);
  pf.initializeGaussian(robot.truth(), 0.05, 0.05);
  Runner r{pf, robot};
  for (int k = 0; k < 40; ++k) {
    r.step(0.5, 0.0);
  }
  robot.teleport({1.0, 4.5, 0.0});
  Pose2D e;
  for (int k = 0; k < 150; ++k) {
    e = r.step(0.5, 0.0);
  }
  return r.result(e);
}

void report(
  const char * name, double success_threshold,
  RunResult (*run)(ParticleFilterConfig, int), const ParticleFilterConfig & cfg, int seeds)
{
  std::vector<double> errors;
  int ok = 0;
  double particles = 0.0;
  double ms = 0.0;
  for (int s = 0; s < seeds; ++s) {
    ParticleFilterConfig c = cfg;
    c.seed = static_cast<std::uint32_t>(s + 1);
    const RunResult r = run(c, s);
    errors.push_back(r.position_error);
    ok += r.position_error < success_threshold ? 1 : 0;
    if (std::getenv("PF_VERBOSE") && r.position_error >= success_threshold) {
      std::printf("  [%s] seed %d failed: position error %.2f m, heading error %.2f rad\n",
        name, s + 1, r.position_error, r.heading_error);
    }
    particles += static_cast<double>(r.final_particles);
    ms += r.ms_per_step;
  }
  std::sort(errors.begin(), errors.end());
  std::printf(
    "| %-20s | %2d/%-2d | %7.3f | %7.0f | %6.2f |\n", name, ok, seeds,
    errors[errors.size() / 2], particles / seeds, ms / seeds);
  std::fflush(stdout);
}

}  // namespace

int main(int argc, char ** argv)
{
  const int seeds = argc > 1 ? std::atoi(argv[1]) : 20;
  ParticleFilterConfig cfg;
  if (argc > 2) {
    cfg.likelihood_exponent = std::atof(argv[2]);
  }
  if (argc > 3) {
    cfg.min_particles = static_cast<std::size_t>(std::atoi(argv[3]));
  }
  if (argc > 4) {
    cfg.kld_err = std::atof(argv[4]);
  }
  std::printf(
    "likelihood_exponent = %.2f, particles = %zu..%zu, kld_err = %.3f, %d seeds per scenario\n\n",
    cfg.likelihood_exponent, cfg.min_particles, cfg.max_particles, cfg.kld_err, seeds);
  std::printf("| Scenario             | Success | Median err [m] | Final N | ms/update |\n");
  std::printf("|----------------------|---------|----------------|---------|-----------|\n");
  // PF_ONLY=tracking|global|kidnap runs a single scenario.
  const char * only = std::getenv("PF_ONLY");
  const auto wanted = [only](const char * s) {return only == nullptr || std::string(only) == s;};
  if (wanted("tracking")) {report("Tracking (< 0.10 m)", 0.10, runTracking, cfg, seeds);}
  if (wanted("global")) {report("Global (< 0.15 m)", 0.15, runGlobal, cfg, seeds);}
  if (wanted("kidnap")) {report("Kidnapped (< 0.30 m)", 0.30, runKidnap, cfg, seeds);}
  return 0;
}
