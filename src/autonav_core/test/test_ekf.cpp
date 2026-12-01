#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "autonav_core/ekf.hpp"

using autonav::DiffDriveEkf;
using autonav::EkfConfig;
using autonav::kPi;

namespace
{

DiffDriveEkf::StateVector makeState(double x, double y, double th, double v, double w)
{
  DiffDriveEkf::StateVector s;
  s << x, y, th, v, w;
  return s;
}

bool isSymmetricPositiveDefinite(const DiffDriveEkf::StateMatrix & P)
{
  if (!P.isApprox(P.transpose(), 1e-9)) {
    return false;
  }
  Eigen::SelfAdjointEigenSolver<DiffDriveEkf::StateMatrix> eig(P);
  return eig.eigenvalues().minCoeff() > 0.0;
}

}  // namespace

TEST(Ekf, PredictsStraightLineMotion)
{
  DiffDriveEkf ekf;
  ekf.reset(makeState(0, 0, 0, 1.0, 0), DiffDriveEkf::StateMatrix::Identity() * 0.01);
  for (int i = 0; i < 100; ++i) {
    ekf.predict(0.01);
  }
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::kX), 1.0, 1e-9);
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::kY), 0.0, 1e-9);
}

TEST(Ekf, PredictsCircularMotion)
{
  // v = 1 m/s, w = pi/2 rad/s for 4 s is one full circle of radius 2/pi: back at the start.
  DiffDriveEkf ekf;
  ekf.reset(makeState(0, 0, 0, 1.0, kPi / 2), DiffDriveEkf::StateMatrix::Identity() * 0.01);
  for (int i = 0; i < 4000; ++i) {
    ekf.predict(0.001);
  }
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::kX), 0.0, 5e-3);
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::kY), 0.0, 5e-3);
  EXPECT_NEAR(autonav::normalizeAngle(ekf.state()(DiffDriveEkf::kTheta)), 0.0, 1e-6);
}

TEST(Ekf, PredictionGrowsUncertainty)
{
  DiffDriveEkf ekf;
  ekf.reset(makeState(0, 0, 0, 0.5, 0.1), DiffDriveEkf::StateMatrix::Identity() * 0.01);
  const double trace_before = ekf.covariance().trace();
  ekf.predict(0.5);
  EXPECT_GT(ekf.covariance().trace(), trace_before);
}

TEST(Ekf, WheelOdometryUpdateReducesVelocityUncertainty)
{
  DiffDriveEkf ekf;
  ekf.reset(makeState(0, 0, 0, 0, 0), DiffDriveEkf::StateMatrix::Identity());
  ASSERT_TRUE(ekf.updateWheelOdometry(0.5, 0.2, 0.01, 0.01));
  EXPECT_LT(ekf.covariance()(DiffDriveEkf::kV, DiffDriveEkf::kV), 0.011);
  EXPECT_LT(ekf.covariance()(DiffDriveEkf::kW, DiffDriveEkf::kW), 0.011);
  // With prior variance 1 and measurement variance 0.01 the estimate moves ~99 % of the way.
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::kV), 0.5 * 1.0 / 1.01, 1e-9);
}

TEST(Ekf, MoreAccurateSensorDominatesFusedEstimate)
{
  EkfConfig cfg;
  cfg.outlier_rejection = false;
  DiffDriveEkf ekf(cfg);
  ekf.reset(makeState(0, 0, 0, 0, 0), DiffDriveEkf::StateMatrix::Identity());
  ekf.updateWheelOdometry(0.0, 0.30, 0.01, 0.1 * 0.1);  // slipping wheels say 0.30 rad/s
  ekf.updateGyro(0.20, 0.01 * 0.01);                    // gyro says 0.20 rad/s
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::kW), 0.20, 0.002);
}

TEST(Ekf, YawInnovationIsWrappedAroundPi)
{
  DiffDriveEkf ekf;
  ekf.reset(makeState(0, 0, kPi - 0.05, 0, 0), DiffDriveEkf::StateMatrix::Identity() * 0.1);
  // Measurement on the other side of the +/-pi seam: the true error is only 0.1 rad.
  ASSERT_TRUE(ekf.updateYaw(-kPi + 0.05, 0.1));
  const double theta = ekf.state()(DiffDriveEkf::kTheta);
  EXPECT_GT(std::abs(theta), kPi - 0.06);  // stayed near +/-pi, did not jump to 0
}

TEST(Ekf, RejectsOutliersWithMahalanobisGate)
{
  DiffDriveEkf ekf;  // outlier rejection on by default
  ekf.reset(makeState(0, 0, 0, 0.5, 0.0), DiffDriveEkf::StateMatrix::Identity() * 1e-4);
  EXPECT_FALSE(ekf.updateGyro(3.0, 1e-4));  // physically implausible spike
  EXPECT_EQ(ekf.rejectedCount(), 1u);
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::kW), 0.0, 1e-12);
  EXPECT_TRUE(ekf.updateGyro(0.005, 1e-4));
}

TEST(Ekf, PoseUpdatePullsEstimateTowardsMeasurement)
{
  DiffDriveEkf ekf;
  ekf.reset(makeState(0, 0, 0, 0, 0), DiffDriveEkf::StateMatrix::Identity());
  ASSERT_TRUE(ekf.updatePose({1.0, -1.0, 0.5}, Eigen::Matrix3d::Identity() * 0.01));
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::kX), 1.0, 0.02);
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::kY), -1.0, 0.02);
  EXPECT_NEAR(ekf.state()(DiffDriveEkf::kTheta), 0.5, 0.02);
}

TEST(Ekf, CovarianceStaysSymmetricPositiveDefinite)
{
  DiffDriveEkf ekf;
  ekf.reset(makeState(0, 0, 0, 0.3, 0.2), DiffDriveEkf::StateMatrix::Identity() * 0.1);
  for (int i = 0; i < 5000; ++i) {
    ekf.predict(0.02);
    ekf.updateWheelOdometry(0.3, 0.2, 1e-4, 1e-3);
    ekf.updateGyro(0.2, 1e-6);
    ASSERT_TRUE(isSymmetricPositiveDefinite(ekf.covariance())) << "at step " << i;
  }
}

// End-to-end scenario: wheel odometry over-reports the turn rate (wheel slip / wrong track
// width). Integrating it alone drifts badly; fusing an accurate gyro fixes the heading.
TEST(Ekf, GyroFusionBeatsWheelDeadReckoning)
{
  std::mt19937 rng(1);
  std::normal_distribution<double> n_v(0.0, 0.02);
  std::normal_distribution<double> n_w_wheel(0.0, 0.02);
  std::normal_distribution<double> n_gyro(0.0, 0.005);

  DiffDriveEkf ekf;
  ekf.reset(DiffDriveEkf::StateVector::Zero(), DiffDriveEkf::StateMatrix::Identity() * 1e-4);

  const double dt = 0.02;
  double tx = 0, ty = 0, tth = 0;  // ground truth
  double ox = 0, oy = 0, oth = 0;  // wheel-only dead reckoning
  for (int k = 0; k < 1500; ++k) {  // 30 s
    const double t = k * dt;
    const double v = 0.5;
    const double w = 0.3 * std::sin(0.2 * t);
    tx += v * std::cos(tth) * dt;
    ty += v * std::sin(tth) * dt;
    tth += w * dt;

    const double v_wheel = v + n_v(rng);
    const double w_wheel = 1.10 * w + 0.02 + n_w_wheel(rng);  // 10 % scale error + bias
    const double w_gyro = w + n_gyro(rng);

    ox += v_wheel * std::cos(oth) * dt;
    oy += v_wheel * std::sin(oth) * dt;
    oth += w_wheel * dt;

    ekf.predict(dt);
    ekf.updateWheelOdometry(v_wheel, w_wheel, 0.02 * 0.02, 0.1 * 0.1);
    ekf.updateGyro(w_gyro, 0.005 * 0.005);
  }

  const double ekf_pos_err = std::hypot(ekf.state()(0) - tx, ekf.state()(1) - ty);
  const double dr_pos_err = std::hypot(ox - tx, oy - ty);
  const double ekf_yaw_err = std::abs(autonav::angleDiff(ekf.state()(2), tth));
  const double dr_yaw_err = std::abs(autonav::angleDiff(oth, tth));

  EXPECT_LT(ekf_yaw_err, 0.05);
  EXPECT_GT(dr_yaw_err, 0.4);
  EXPECT_LT(ekf_pos_err, dr_pos_err / 3.0);
}
