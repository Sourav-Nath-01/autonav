#include "autonav_core/particle_filter.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace autonav
{

ParticleFilter::ParticleFilter(const ParticleFilterConfig & config, OccupancyGrid map)
: config_(config), rng_(config.seed)
{
  if (config_.min_particles == 0 || config_.max_particles < config_.min_particles) {
    throw std::invalid_argument("ParticleFilter: need 0 < min_particles <= max_particles");
  }
  setMap(std::move(map));
}

void ParticleFilter::setMap(OccupancyGrid map)
{
  map_ = std::move(map);
  distance_field_ = computeDistanceField(map_);
  free_cells_.clear();
  for (int y = 0; y < map_.height(); ++y) {
    for (int x = 0; x < map_.width(); ++x) {
      if (map_.isFree(x, y)) {
        free_cells_.push_back({x, y});
      }
    }
  }
  if (free_cells_.empty()) {
    throw std::invalid_argument("ParticleFilter: map has no free cells");
  }
}

void ParticleFilter::initializeGaussian(const Pose2D & mean, double std_xy, double std_theta)
{
  // normal_distribution requires stddev > 0, so a zero spread is handled explicitly.
  std::normal_distribution<double> std_normal(0.0, 1.0);
  const double sxy = std::max(0.0, std_xy);
  const double sth = std::max(0.0, std_theta);
  const double w = 1.0 / static_cast<double>(config_.max_particles);
  particles_.assign(config_.max_particles, Particle{});
  for (auto & p : particles_) {
    p.pose.x = mean.x + sxy * std_normal(rng_);
    p.pose.y = mean.y + sxy * std_normal(rng_);
    p.pose.theta = normalizeAngle(mean.theta + sth * std_normal(rng_));
    p.weight = w;
  }
  w_slow_ = w_fast_ = 0.0;
}

void ParticleFilter::initializeUniform()
{
  const double w = 1.0 / static_cast<double>(config_.max_particles);
  particles_.assign(config_.max_particles, Particle{});
  for (auto & p : particles_) {
    p.pose = sampleFreePose();
    p.weight = w;
  }
  w_slow_ = w_fast_ = 0.0;
}

Pose2D ParticleFilter::sampleFreePose()
{
  std::uniform_int_distribution<std::size_t> pick(0, free_cells_.size() - 1);
  std::uniform_real_distribution<double> unit(-0.5, 0.5);
  std::uniform_real_distribution<double> heading(-kPi, kPi);
  const GridCell & c = free_cells_[pick(rng_)];
  const Point2D centre = map_.mapToWorld(c.x, c.y);
  const double r = map_.resolution();
  return {centre.x + unit(rng_) * r, centre.y + unit(rng_) * r, heading(rng_)};
}

void ParticleFilter::predict(const Pose2D & odom_prev, const Pose2D & odom_curr)
{
  // Decompose the odometry increment into rotate -> translate -> rotate.
  const double dx = odom_curr.x - odom_prev.x;
  const double dy = odom_curr.y - odom_prev.y;
  const double trans = std::hypot(dx, dy);
  // For tiny translations atan2 is numerically meaningless, so attribute all rotation to rot2.
  const double rot1 = trans < 0.01 ? 0.0 : angleDiff(std::atan2(dy, dx), odom_prev.theta);
  const double rot2 = angleDiff(angleDiff(odom_curr.theta, odom_prev.theta), rot1);

  // Driving backwards gives rot1 ~ pi. Measure rotation noise relative to the
  // nearer of forward/backward so reversing doesn't inject ~pi of heading noise.
  const auto rot_for_noise = [](double rot) {
      return std::min(std::abs(angleDiff(rot, 0.0)), std::abs(angleDiff(rot, kPi)));
    };
  const double r1n = rot_for_noise(rot1);
  const double r2n = rot_for_noise(rot2);

  const double sd_rot1 = std::sqrt(config_.alpha1 * r1n * r1n + config_.alpha2 * trans * trans);
  const double sd_trans = std::sqrt(
    config_.alpha3 * trans * trans + config_.alpha4 * (r1n * r1n + r2n * r2n));
  const double sd_rot2 = std::sqrt(config_.alpha1 * r2n * r2n + config_.alpha2 * trans * trans);

  std::normal_distribution<double> std_normal(0.0, 1.0);
  for (auto & p : particles_) {
    const double r1 = rot1 - sd_rot1 * std_normal(rng_);
    const double t = trans - sd_trans * std_normal(rng_);
    const double r2 = rot2 - sd_rot2 * std_normal(rng_);
    p.pose.x += t * std::cos(p.pose.theta + r1);
    p.pose.y += t * std::sin(p.pose.theta + r1);
    p.pose.theta = normalizeAngle(p.pose.theta + r1 + r2);
  }
}

double ParticleFilter::obstacleDistance(double wx, double wy) const
{
  int mx = 0;
  int my = 0;
  if (!map_.worldToMap(wx, wy, mx, my)) {
    return config_.max_obstacle_distance;
  }
  return std::min(
    static_cast<double>(distance_field_[map_.index(mx, my)]), config_.max_obstacle_distance);
}

void ParticleFilter::update(const LaserScan2D & scan, const Pose2D & laser_in_base)
{
  if (particles_.empty() || scan.ranges.empty() || scan.range_max <= 0.0) {
    return;
  }

  // 1. Evenly subsample valid beams; store their endpoints in the laser frame.
  //    Max-range readings are skipped: they carry no information about where an obstacle is.
  const std::size_t n = scan.ranges.size();
  const std::size_t step = std::max<std::size_t>(1, n / std::max<std::size_t>(1, config_.max_beams));
  std::vector<Point2D> endpoints;
  endpoints.reserve(n / step + 1);
  for (std::size_t i = 0; i < n; i += step) {
    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r <= scan.range_min || r >= scan.range_max) {
      continue;
    }
    const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    endpoints.push_back({r * std::cos(a), r * std::sin(a)});
  }
  if (endpoints.empty()) {
    return;
  }

  // 2. Log-likelihood of the scan for every particle (log space avoids underflow).
  const double inv_two_sigma_sq = 1.0 / (2.0 * config_.sigma_hit * config_.sigma_hit);
  const double rand_term = config_.z_rand / scan.range_max;
  std::vector<double> log_lik(particles_.size());
  for (std::size_t i = 0; i < particles_.size(); ++i) {
    const Pose2D laser_pose = compose(particles_[i].pose, laser_in_base);
    double ll = 0.0;
    for (const auto & e : endpoints) {
      const Point2D w = transformPoint(laser_pose, e);
      const double d = obstacleDistance(w.x, w.y);
      ll += std::log(config_.z_hit * std::exp(-d * d * inv_two_sigma_sq) + rand_term);
    }
    log_lik[i] = ll;
  }

  // 3. Bayes update w_i <- w_i * p(z | x_i), shifted by the max for numerical stability.
  //    For augmented MCL we track the per-beam geometric-mean likelihood, which stays in a
  //    sensible numeric range regardless of how many beams were used.
  const double max_ll = *std::max_element(log_lik.begin(), log_lik.end());
  const double n_beams = static_cast<double>(endpoints.size());
  double avg_beam_likelihood = 0.0;
  const double s = config_.likelihood_exponent;
  for (std::size_t i = 0; i < particles_.size(); ++i) {
    avg_beam_likelihood += particles_[i].weight * std::exp(log_lik[i] / n_beams);
    particles_[i].weight *= std::exp(s * (log_lik[i] - max_ll));
  }
  normalizeWeights();

  if (config_.alpha_slow > 0.0 && config_.alpha_fast > 0.0) {
    if (w_slow_ == 0.0) {
      w_slow_ = w_fast_ = avg_beam_likelihood;
    } else {
      w_slow_ += config_.alpha_slow * (avg_beam_likelihood - w_slow_);
      w_fast_ += config_.alpha_fast * (avg_beam_likelihood - w_fast_);
    }
  }
}

void ParticleFilter::normalizeWeights()
{
  double sum = 0.0;
  for (const auto & p : particles_) {
    sum += p.weight;
  }
  if (!(sum > 0.0) || !std::isfinite(sum)) {
    // Degenerate case (every weight underflowed): fall back to uniform weights.
    const double w = 1.0 / static_cast<double>(particles_.size());
    for (auto & p : particles_) {
      p.weight = w;
    }
    return;
  }
  for (auto & p : particles_) {
    p.weight /= sum;
  }
}

double ParticleFilter::effectiveSampleSize() const
{
  double sum_sq = 0.0;
  for (const auto & p : particles_) {
    sum_sq += p.weight * p.weight;
  }
  return sum_sq > 0.0 ? 1.0 / sum_sq : 0.0;
}

double ParticleFilter::injectionProbability() const
{
  if (w_slow_ <= 0.0) {
    return 0.0;
  }
  return std::max(0.0, 1.0 - w_fast_ / w_slow_);
}

bool ParticleFilter::resampleIfNeeded()
{
  const std::size_t n = particles_.size();
  if (n == 0 || effectiveSampleSize() >= config_.resample_threshold * static_cast<double>(n)) {
    return false;
  }

  std::vector<Particle> resampled =
    config_.min_particles == config_.max_particles ? resampleLowVariance(n) : resampleKld();

  const double w = 1.0 / static_cast<double>(resampled.size());
  for (auto & p : resampled) {
    p.weight = w;
  }
  particles_ = std::move(resampled);
  return true;
}

std::vector<Particle> ParticleFilter::resampleLowVariance(std::size_t count)
{
  // Systematic resampling: one random number, `count` evenly spaced pointers into the CDF.
  // O(N), and lower variance than independent draws: every particle with weight >= 1/count
  // is guaranteed to survive.
  const std::size_t n = particles_.size();
  const double step = 1.0 / static_cast<double>(count);
  std::uniform_real_distribution<double> u0(0.0, step);
  const double r = u0(rng_);
  std::vector<Particle> resampled;
  resampled.reserve(count);
  double cumulative = particles_[0].weight;
  std::size_t i = 0;
  for (std::size_t m = 0; m < count; ++m) {
    const double u = r + static_cast<double>(m) * step;
    while (u > cumulative && i + 1 < n) {
      ++i;
      cumulative += particles_[i].weight;
    }
    resampled.push_back(particles_[i]);
  }

  // Augmented MCL: if recent measurements fit much worse than the long-term average,
  // the robot may have been kidnapped, so replace some particles with random poses.
  // The averages are deliberately not reset here (unlike AMCL): resetting would make the
  // "bad" likelihood the new baseline and stop the injection before the filter recovers.
  const double p_inject = injectionProbability();
  if (p_inject > 0.0) {
    std::bernoulli_distribution inject(p_inject);
    for (auto & p : resampled) {
      if (inject(rng_)) {
        p.pose = sampleFreePose();
      }
    }
  }
  return resampled;
}

std::size_t ParticleFilter::kldSampleCount(std::size_t occupied_bins) const
{
  if (occupied_bins <= 1) {
    return config_.min_particles;
  }
  // Wilson-Hilferty approximation of the chi-square quantile with k-1 degrees of freedom.
  const double k1 = static_cast<double>(occupied_bins - 1);
  const double b = 2.0 / (9.0 * k1);
  const double x = 1.0 - b + std::sqrt(b) * config_.kld_z;
  return static_cast<std::size_t>(std::ceil(k1 / (2.0 * config_.kld_err) * x * x * x));
}

std::vector<Particle> ParticleFilter::resampleKld()
{
  // KLD-sampling (Fox 2003): draw particles one at a time and stop once the sample count reaches
  // the KLD bound for the number of histogram bins the new set occupies. A spread-out posterior
  // (global localization, or right after random injection) occupies many bins -> many particles;
  // a converged one occupies few -> few particles. Draws are multinomial because the final count
  // is not known in advance. Injected random particles land in new bins, so the set grows
  // automatically while the filter is searching for a lost robot.
  const std::size_t n = particles_.size();
  std::vector<double> cdf(n);
  double running = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    running += particles_[i].weight;
    cdf[i] = running;
  }

  const auto bin_key = [this](const Pose2D & p) {
      // Pack three 21-bit bin indices into one 64-bit key (offset keeps them non-negative).
      constexpr std::int64_t kOffset = 1 << 20;
      constexpr std::int64_t kMask = (1 << 21) - 1;
      const auto ix = static_cast<std::int64_t>(std::floor(p.x / config_.kld_bin_xy)) + kOffset;
      const auto iy = static_cast<std::int64_t>(std::floor(p.y / config_.kld_bin_xy)) + kOffset;
      const auto it =
        static_cast<std::int64_t>(std::floor((p.theta + kPi) / config_.kld_bin_theta));
      return ((ix & kMask) << 42) | ((iy & kMask) << 21) | (it & kMask);
    };

  const double p_inject = injectionProbability();  // augmented MCL, see resampleLowVariance()
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  std::unordered_set<std::int64_t> bins;
  std::vector<Particle> resampled;
  resampled.reserve(config_.max_particles);
  std::size_t target = config_.min_particles;

  while (resampled.size() < std::max(target, config_.min_particles) &&
    resampled.size() < config_.max_particles)
  {
    Particle p;
    if (p_inject > 0.0 && u01(rng_) < p_inject) {
      p.pose = sampleFreePose();
    } else {
      const double r = u01(rng_) * running;
      const auto it = std::upper_bound(cdf.begin(), cdf.end(), r);
      p = particles_[std::min<std::size_t>(static_cast<std::size_t>(it - cdf.begin()), n - 1)];
    }
    resampled.push_back(p);
    if (bins.insert(bin_key(p.pose)).second) {
      target = kldSampleCount(bins.size());
    }
  }
  return resampled;
}

Pose2D ParticleFilter::estimate() const
{
  double x = 0.0;
  double y = 0.0;
  double c = 0.0;
  double s = 0.0;
  for (const auto & p : particles_) {
    x += p.weight * p.pose.x;
    y += p.weight * p.pose.y;
    c += p.weight * std::cos(p.pose.theta);
    s += p.weight * std::sin(p.pose.theta);
  }
  return {x, y, std::atan2(s, c)};
}

Eigen::Matrix3d ParticleFilter::covariance() const
{
  const Pose2D mean = estimate();
  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (const auto & p : particles_) {
    const Eigen::Vector3d d(
      p.pose.x - mean.x, p.pose.y - mean.y, angleDiff(p.pose.theta, mean.theta));
    cov += p.weight * d * d.transpose();
  }
  return cov;
}

}  // namespace autonav
