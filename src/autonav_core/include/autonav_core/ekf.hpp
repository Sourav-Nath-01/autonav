// Extended Kalman Filter for a differential-drive robot.
//
// State      x = [x, y, theta, v, w]^T   (pose in the odom frame + body velocities)
// Motion     constant-velocity unicycle model
// Sensors    wheel odometry (v, w), gyroscope (w), absolute yaw, absolute pose
//
// Derivation and tuning notes: docs/ekf.md
#pragma once

#include <array>
#include <cstddef>

#include <Eigen/Dense>

#include "autonav_core/geometry.hpp"

namespace autonav
{

struct EkfConfig
{
  /// Process-noise spectral density for each state [x, y, theta, v, w].
  /// The discrete process noise used in predict(dt) is Q = diag(process_noise) * dt.
  /// v and w get the large values: they absorb un-modelled accelerations.
  std::array<double, 5> process_noise{{1e-4, 1e-4, 1e-4, 0.5, 1.0}};

  /// Reject measurements whose Mahalanobis distance exceeds the 99% chi-square
  /// bound for their dimension (protects the filter from wheel slip spikes, etc.).
  bool outlier_rejection{true};
};

class DiffDriveEkf
{
public:
  static constexpr int kStateSize = 5;
  enum StateIndex : int { kX = 0, kY = 1, kTheta = 2, kV = 3, kW = 4 };

  using StateVector = Eigen::Matrix<double, kStateSize, 1>;
  using StateMatrix = Eigen::Matrix<double, kStateSize, kStateSize>;

  explicit DiffDriveEkf(const EkfConfig & config = EkfConfig{});

  /// Reset the filter to a known state and covariance.
  void reset(const StateVector & x0, const StateMatrix & P0);

  /// Propagate the state and covariance forward by dt seconds.
  void predict(double dt);

  /// Fuse a wheel-odometry twist measurement (body-frame v and w).
  /// Returns false if the measurement was rejected as an outlier.
  bool updateWheelOdometry(double v, double w, double var_v, double var_w);

  /// Fuse a gyroscope yaw-rate measurement.
  bool updateGyro(double w, double var_w);

  /// Fuse an absolute heading measurement (e.g. IMU orientation with magnetometer).
  bool updateYaw(double yaw, double var_yaw);

  /// Fuse an absolute pose measurement [x, y, theta] with a 3x3 covariance.
  bool updatePose(const Pose2D & pose, const Eigen::Matrix3d & covariance);

  const StateVector & state() const {return x_;}
  const StateMatrix & covariance() const {return P_;}
  Pose2D pose() const {return {x_(kX), x_(kY), x_(kTheta)};}

  /// Number of measurements rejected by the Mahalanobis gate since construction.
  std::size_t rejectedCount() const {return rejected_count_;}

private:
  /// Generic linear(ised) Kalman update given an already computed innovation
  /// (computing the innovation in the caller lets us wrap angular residuals).
  template<int M>
  bool update(
    const Eigen::Matrix<double, M, 1> & innovation,
    const Eigen::Matrix<double, M, kStateSize> & H,
    const Eigen::Matrix<double, M, M> & R);

  EkfConfig config_;
  StateVector x_;
  StateMatrix P_;
  std::size_t rejected_count_{0};
};

}  // namespace autonav
