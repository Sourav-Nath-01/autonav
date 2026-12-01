#include "autonav_core/ekf.hpp"

#include <cmath>

namespace autonav
{

namespace
{
/// 99% quantile of the chi-square distribution for 1, 2 and 3 degrees of freedom.
double chiSquare99(int dof)
{
  switch (dof) {
    case 1: return 6.635;
    case 2: return 9.210;
    case 3: return 11.345;
    default: return 15.086;  // 5 dof
  }
}
}  // namespace

DiffDriveEkf::DiffDriveEkf(const EkfConfig & config)
: config_(config)
{
  x_.setZero();
  P_ = StateMatrix::Identity() * 1e-3;
}

void DiffDriveEkf::reset(const StateVector & x0, const StateMatrix & P0)
{
  x_ = x0;
  x_(kTheta) = normalizeAngle(x_(kTheta));
  P_ = P0;
}

void DiffDriveEkf::predict(double dt)
{
  if (dt <= 0.0) {
    return;
  }

  const double theta = x_(kTheta);
  const double v = x_(kV);
  const double w = x_(kW);
  const double c = std::cos(theta);
  const double s = std::sin(theta);

  // x_k+1 = f(x_k): constant-velocity unicycle model, first-order integration.
  x_(kX) += v * c * dt;
  x_(kY) += v * s * dt;
  x_(kTheta) = normalizeAngle(theta + w * dt);

  // F = df/dx evaluated at the previous state.
  StateMatrix F = StateMatrix::Identity();
  F(kX, kTheta) = -v * s * dt;
  F(kX, kV) = c * dt;
  F(kY, kTheta) = v * c * dt;
  F(kY, kV) = s * dt;
  F(kTheta, kW) = dt;

  StateMatrix Q = StateMatrix::Zero();
  for (int i = 0; i < kStateSize; ++i) {
    Q(i, i) = config_.process_noise[static_cast<std::size_t>(i)] * dt;
  }

  P_ = F * P_ * F.transpose() + Q;
  P_ = 0.5 * (P_ + P_.transpose());
}

template<int M>
bool DiffDriveEkf::update(
  const Eigen::Matrix<double, M, 1> & innovation,
  const Eigen::Matrix<double, M, kStateSize> & H,
  const Eigen::Matrix<double, M, M> & R)
{
  // Innovation covariance S = H P H^T + R.
  const Eigen::Matrix<double, M, M> S = H * P_ * H.transpose() + R;
  const Eigen::LDLT<Eigen::Matrix<double, M, M>> S_ldlt(S);
  if (S_ldlt.info() != Eigen::Success || !S_ldlt.isPositive()) {
    return false;
  }

  if (config_.outlier_rejection) {
    const double mahalanobis_sq = innovation.dot(S_ldlt.solve(innovation));
    if (mahalanobis_sq > chiSquare99(M)) {
      ++rejected_count_;
      return false;
    }
  }

  // Kalman gain K = P H^T S^-1, computed with a solve instead of an explicit inverse:
  // K^T = S^-1 (H P)   because S and P are symmetric.
  const Eigen::Matrix<double, kStateSize, M> K = S_ldlt.solve(H * P_).transpose();

  x_ += K * innovation;
  x_(kTheta) = normalizeAngle(x_(kTheta));

  // Joseph form: P = (I - KH) P (I - KH)^T + K R K^T. It stays symmetric
  // positive semi-definite under rounding, unlike the short form (I - KH) P.
  const StateMatrix I_KH = StateMatrix::Identity() - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();
  P_ = 0.5 * (P_ + P_.transpose());
  return true;
}

bool DiffDriveEkf::updateWheelOdometry(double v, double w, double var_v, double var_w)
{
  Eigen::Matrix<double, 2, kStateSize> H = Eigen::Matrix<double, 2, kStateSize>::Zero();
  H(0, kV) = 1.0;
  H(1, kW) = 1.0;
  const Eigen::Vector2d innovation(v - x_(kV), w - x_(kW));
  const Eigen::Matrix2d R = Eigen::Vector2d(var_v, var_w).asDiagonal();
  return update<2>(innovation, H, R);
}

bool DiffDriveEkf::updateGyro(double w, double var_w)
{
  Eigen::Matrix<double, 1, kStateSize> H = Eigen::Matrix<double, 1, kStateSize>::Zero();
  H(0, kW) = 1.0;
  const Eigen::Matrix<double, 1, 1> innovation(w - x_(kW));
  const Eigen::Matrix<double, 1, 1> R(var_w);
  return update<1>(innovation, H, R);
}

bool DiffDriveEkf::updateYaw(double yaw, double var_yaw)
{
  Eigen::Matrix<double, 1, kStateSize> H = Eigen::Matrix<double, 1, kStateSize>::Zero();
  H(0, kTheta) = 1.0;
  // Wrap the residual: measuring -3.13 rad while estimating +3.13 rad is a 0.02 rad error, not 6.26.
  const Eigen::Matrix<double, 1, 1> innovation(angleDiff(yaw, x_(kTheta)));
  const Eigen::Matrix<double, 1, 1> R(var_yaw);
  return update<1>(innovation, H, R);
}

bool DiffDriveEkf::updatePose(const Pose2D & pose, const Eigen::Matrix3d & covariance)
{
  Eigen::Matrix<double, 3, kStateSize> H = Eigen::Matrix<double, 3, kStateSize>::Zero();
  H(0, kX) = 1.0;
  H(1, kY) = 1.0;
  H(2, kTheta) = 1.0;
  const Eigen::Vector3d innovation(
    pose.x - x_(kX), pose.y - x_(kY), angleDiff(pose.theta, x_(kTheta)));
  return update<3>(innovation, H, covariance);
}

}  // namespace autonav
