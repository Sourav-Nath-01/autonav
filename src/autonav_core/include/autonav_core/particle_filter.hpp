// Monte Carlo Localization (particle filter) on a known 2D occupancy map.
//
//   Motion model      sampled odometry model        (Probabilistic Robotics, Table 5.6)
//   Sensor model      likelihood field              (Table 6.3)
//   Resampling        only when N_eff drops: low-variance for a fixed particle count,
//                     KLD-sampling (Fox 2003) when the count is adaptive
//   Recovery          augmented MCL random injection (Table 8.3) -> kidnapped-robot recovery
//
// Derivation and tuning notes: docs/particle_filter.md
#pragma once

#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

#include <Eigen/Dense>

#include "autonav_core/geometry.hpp"
#include "autonav_core/occupancy_grid.hpp"

namespace autonav
{

/// Minimal planar laser scan (mirrors sensor_msgs/LaserScan).
struct LaserScan2D
{
  double angle_min{0.0};
  double angle_increment{0.0};
  double range_min{0.0};
  double range_max{0.0};
  std::vector<float> ranges;
};

struct ParticleFilterConfig
{
  /// Particle count bounds. Filters are initialised with max_particles; KLD-sampling then
  /// adapts the count between the bounds. min == max gives a fixed-size filter.
  std::size_t min_particles{500};
  std::size_t max_particles{8000};

  // KLD-sampling: choose N so that, with probability given by kld_z, the KL divergence between
  // the sample-based and the true posterior is below kld_err (histogram with the bin sizes below).
  double kld_err{0.05};
  double kld_z{2.326};  ///< upper standard-normal quantile (2.326 = 99 %)
  double kld_bin_xy{0.5};
  double kld_bin_theta{0.1745};  ///< 10 degrees

  // Odometry motion-model noise. Larger = trust odometry less.
  double alpha1{0.2};  ///< rotation noise caused by rotation
  double alpha2{0.2};  ///< rotation noise caused by translation
  double alpha3{0.2};  ///< translation noise caused by translation
  double alpha4{0.2};  ///< translation noise caused by rotation

  // Likelihood-field sensor model.
  double sigma_hit{0.2};              ///< std-dev of the range error [m]
  double z_hit{0.95};                 ///< weight of the "hit" (Gaussian) component
  double z_rand{0.05};                ///< weight of the uniform "random reading" component
  double max_obstacle_distance{2.0};  ///< distance-field cap [m]
  std::size_t max_beams{60};          ///< beams used per scan (evenly subsampled)
  /// Particle weights use p(z|x)^likelihood_exponent. Neighbouring beams are correlated, so the
  /// product over beams is over-confident in theory; an exponent < 1 compensates. In simulation
  /// (50 seeds) 1.0 / 0.3 / 0.1 gave the same global-localization success rate, so the default
  /// is the plain Bayes update. Worth re-tuning on real LiDAR data. See docs/particle_filter.md.
  double likelihood_exponent{1.0};

  /// Resample only when the effective sample size N_eff < resample_threshold * N.
  double resample_threshold{0.5};

  /// Augmented-MCL averaging rates (0 < alpha_slow << alpha_fast). Set both to 0 to disable.
  double alpha_slow{0.001};
  double alpha_fast{0.1};

  std::uint32_t seed{42};
};

struct Particle
{
  Pose2D pose;
  double weight{0.0};
};

class ParticleFilter
{
public:
  ParticleFilter(const ParticleFilterConfig & config, OccupancyGrid map);

  /// Replace the map and recompute the likelihood field.
  void setMap(OccupancyGrid map);

  /// Pose tracking: particles drawn from a Gaussian around `mean`.
  void initializeGaussian(const Pose2D & mean, double std_xy, double std_theta);

  /// Global localization: particles drawn uniformly over the free space.
  void initializeUniform();

  /// Motion update from two consecutive odometry poses (odom frame).
  void predict(const Pose2D & odom_prev, const Pose2D & odom_curr);

  /// Measurement update. `laser_in_base` is the scanner's mounting pose on the robot.
  void update(const LaserScan2D & scan, const Pose2D & laser_in_base);

  /// Resample only if N_eff is low. Returns true if it resampled.
  bool resampleIfNeeded();

  /// KLD bound: particles needed when the posterior occupies `occupied_bins` histogram bins.
  std::size_t kldSampleCount(std::size_t occupied_bins) const;

  /// Weighted mean pose (circular mean for the heading).
  /// Call it after update() and before resampleIfNeeded(): at that point the weights still
  /// reflect the measurement, and freshly injected random particles are not yet in the set.
  Pose2D estimate() const;

  /// Weighted covariance of [x, y, theta].
  Eigen::Matrix3d covariance() const;

  /// N_eff = 1 / sum(w_i^2) for normalised weights.
  double effectiveSampleSize() const;

  /// Current augmented-MCL injection probability max(0, 1 - w_fast / w_slow).
  double injectionProbability() const;

  const std::vector<Particle> & particles() const {return particles_;}
  const OccupancyGrid & map() const {return map_;}

  /// Likelihood-field lookup: distance [m] from a world point to the nearest obstacle (capped).
  double obstacleDistance(double wx, double wy) const;

private:
  Pose2D sampleFreePose();
  void normalizeWeights();
  std::vector<Particle> resampleLowVariance(std::size_t count);
  std::vector<Particle> resampleKld();

  ParticleFilterConfig config_;
  OccupancyGrid map_;
  std::vector<float> distance_field_;
  std::vector<GridCell> free_cells_;
  std::vector<Particle> particles_;
  std::mt19937 rng_;
  double w_slow_{0.0};
  double w_fast_{0.0};
};

}  // namespace autonav
