// Fuses wheel odometry with the IMU through autonav::DiffDriveEkf and owns the
// odom -> base_footprint transform.
//
// It deliberately fuses the wheel *twist* (v, w) rather than the wheel *pose*: the simulated
// robot's wheel separation is miscalibrated, so its integrated pose under-reports in-place
// turns by about 12 %. Feeding the pose in would copy that drift; feeding the twist in and
// correcting the yaw rate with the gyro is what actually removes it.
//
// Published:   /odometry/filtered  (nav_msgs/Odometry, odom -> base_footprint)
//              TF odom -> base_footprint
// Subscribed:  /wheel/odom         (nav_msgs/Odometry, twist is used, pose is ignored)
//              /imu                (sensor_msgs/Imu, yaw rate and optionally absolute yaw)

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "autonav_core/ekf.hpp"
#include "autonav_localization/conversions.hpp"

namespace autonav_localization
{

class EkfNode : public rclcpp::Node
{
public:
  EkfNode()
  : rclcpp::Node("ekf_localization")
  {
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    const double publish_rate = declare_parameter<double>("publish_rate", 50.0);

    // Measurement variances. The wheel twist is trusted far less in yaw rate than the gyro,
    // which is the whole point of the fusion.
    var_v_ = declare_parameter<double>("wheel_linear_variance", 4e-4);
    var_w_ = declare_parameter<double>("wheel_angular_variance", 2e-2);
    var_gyro_ = declare_parameter<double>("gyro_variance", 4e-5);
    use_imu_yaw_ = declare_parameter<bool>("use_imu_yaw", false);
    var_imu_yaw_ = declare_parameter<double>("imu_yaw_variance", 1e-2);
    // A gyro bias shows up as a slow yaw drift; the simulated IMU has none, so this is off.
    prefer_message_covariance_ =
      declare_parameter<bool>("use_message_covariance", false);

    autonav::EkfConfig config;
    const auto process_noise = declare_parameter<std::vector<double>>(
      "process_noise", {1e-4, 1e-4, 1e-4, 0.5, 1.0});
    if (process_noise.size() != config.process_noise.size()) {
      throw std::runtime_error("'process_noise' must have 5 entries [x, y, theta, v, w]");
    }
    std::copy(process_noise.begin(), process_noise.end(), config.process_noise.begin());
    config.outlier_rejection = declare_parameter<bool>("outlier_rejection", true);
    ekf_ = std::make_unique<autonav::DiffDriveEkf>(config);

    const auto initial_pose = declare_parameter<std::vector<double>>(
      "initial_pose", {0.0, 0.0, 0.0});
    if (initial_pose.size() != 3) {
      throw std::runtime_error("'initial_pose' must have 3 entries [x, y, yaw]");
    }
    autonav::DiffDriveEkf::StateVector x0 = autonav::DiffDriveEkf::StateVector::Zero();
    x0(autonav::DiffDriveEkf::kX) = initial_pose[0];
    x0(autonav::DiffDriveEkf::kY) = initial_pose[1];
    x0(autonav::DiffDriveEkf::kTheta) = initial_pose[2];
    // The robot starts at a known pose and at rest, so only the velocities are uncertain.
    autonav::DiffDriveEkf::StateMatrix p0 = autonav::DiffDriveEkf::StateMatrix::Zero();
    p0.diagonal() << 1e-6, 1e-6, 1e-6, 1e-2, 1e-2;
    ekf_->reset(x0, p0);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "wheel/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {onWheelOdom(*msg);});
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {onImu(*msg);});

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odometry/filtered", 10);
    if (publish_tf_) {
      broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate), [this] {publishEstimate();});

    RCLCPP_INFO(
      get_logger(), "EKF ready: fusing wheel twist + gyro, publishing %s -> %s at %.0f Hz",
      odom_frame_.c_str(), base_frame_.c_str(), publish_rate);
  }

private:
  /// Advance the filter to `stamp`, ignoring out-of-order or duplicate messages.
  /// Returns false when the caller's measurement should be dropped.
  bool predictTo(const rclcpp::Time & stamp)
  {
    if (!initialised_) {
      last_predict_ = stamp;
      initialised_ = true;
      return true;
    }
    const double dt = (stamp - last_predict_).seconds();
    if (dt < 0.0) {
      // A jump backwards means the clock was reset (e.g. the simulation restarted).
      if (dt < -0.5) {
        RCLCPP_WARN(get_logger(), "Time jumped backwards by %.2f s; resyncing", -dt);
        last_predict_ = stamp;
      }
      return false;
    }
    if (dt == 0.0) {
      return true;  // same stamp as the previous measurement: predict is a no-op
    }
    if (dt > 1.0) {
      RCLCPP_WARN(get_logger(), "Gap of %.2f s in sensor data; the covariance will jump", dt);
    }
    ekf_->predict(dt);
    last_predict_ = stamp;
    return true;
  }

  void onWheelOdom(const nav_msgs::msg::Odometry & msg)
  {
    if (!predictTo(msg.header.stamp)) {
      return;
    }
    double var_v = var_v_;
    double var_w = var_w_;
    if (prefer_message_covariance_) {
      // twist_covariance is also [x, y, z, roll, pitch, yaw]-ordered: vx at 0, wz at 35.
      if (msg.twist.covariance[0] > 0.0) {
        var_v = msg.twist.covariance[0];
      }
      if (msg.twist.covariance[35] > 0.0) {
        var_w = msg.twist.covariance[35];
      }
    }
    if (!ekf_->updateWheelOdometry(
        msg.twist.twist.linear.x, msg.twist.twist.angular.z, var_v, var_w))
    {
      RCLCPP_DEBUG(get_logger(), "Wheel twist rejected as an outlier");
    }
    have_measurement_ = true;
  }

  void onImu(const sensor_msgs::msg::Imu & msg)
  {
    if (!predictTo(msg.header.stamp)) {
      return;
    }
    double var_gyro = var_gyro_;
    if (prefer_message_covariance_ && msg.angular_velocity_covariance[8] > 0.0) {
      var_gyro = msg.angular_velocity_covariance[8];  // (z, z) of a 3x3 row-major block
    }
    ekf_->updateGyro(msg.angular_velocity.z, var_gyro);

    if (use_imu_yaw_) {
      // Only meaningful with a magnetometer or a simulated absolute-orientation sensor;
      // a bare gyro's integrated yaw is already covered by updateGyro().
      ekf_->updateYaw(yawFromQuaternion(msg.orientation), var_imu_yaw_);
    }
    have_measurement_ = true;
  }

  void publishEstimate()
  {
    if (!have_measurement_) {
      return;  // nothing to say until a sensor has spoken
    }
    const auto pose = ekf_->pose();
    const auto & x = ekf_->state();
    const auto & cov = ekf_->covariance();

    nav_msgs::msg::Odometry msg;
    msg.header.stamp = last_predict_;
    msg.header.frame_id = odom_frame_;
    msg.child_frame_id = base_frame_;
    msg.pose.pose = poseToMsg(pose);

    // Pose block: the EKF's [x, y, theta] covariance scattered onto the ROS axes.
    Eigen::Matrix3d pose_cov;
    const int pose_idx[3] = {
      autonav::DiffDriveEkf::kX, autonav::DiffDriveEkf::kY, autonav::DiffDriveEkf::kTheta};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        pose_cov(i, j) = cov(pose_idx[i], pose_idx[j]);
      }
    }
    covarianceToMsg(pose_cov, msg.pose.covariance);

    msg.twist.twist.linear.x = x(autonav::DiffDriveEkf::kV);
    msg.twist.twist.angular.z = x(autonav::DiffDriveEkf::kW);
    msg.twist.covariance[0] = cov(autonav::DiffDriveEkf::kV, autonav::DiffDriveEkf::kV);
    msg.twist.covariance[35] = cov(autonav::DiffDriveEkf::kW, autonav::DiffDriveEkf::kW);
    odom_pub_->publish(msg);

    if (broadcaster_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = msg.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = pose.x;
      tf.transform.translation.y = pose.y;
      tf.transform.rotation = quaternionFromYaw(pose.theta);
      broadcaster_->sendTransform(tf);
    }
  }

  std::string odom_frame_;
  std::string base_frame_;
  bool publish_tf_{true};
  double var_v_{0.0};
  double var_w_{0.0};
  double var_gyro_{0.0};
  bool use_imu_yaw_{false};
  double var_imu_yaw_{0.0};
  bool prefer_message_covariance_{false};

  std::unique_ptr<autonav::DiffDriveEkf> ekf_;
  bool initialised_{false};
  bool have_measurement_{false};
  rclcpp::Time last_predict_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace autonav_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<autonav_localization::EkfNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("ekf_localization"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
