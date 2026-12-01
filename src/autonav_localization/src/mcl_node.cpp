// Monte Carlo Localization on a known map, wrapping autonav::ParticleFilter.
//
// The node owns the map -> odom transform. It never touches odom -> base_footprint: that
// belongs to ekf_node. MCL only estimates the *correction* between the drifting odometry
// frame and the map, which is why a localization failure degrades into drift rather than
// into a teleporting robot.
//
// Published:   /amcl_pose      (geometry_msgs/PoseWithCovarianceStamped, in the map frame)
//              /particle_cloud (geometry_msgs/PoseArray, for RViz)
//              TF map -> odom
// Subscribed:  /scan, /map, /initialpose

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "autonav_core/particle_filter.hpp"
#include "autonav_localization/conversions.hpp"

namespace autonav_localization
{

class MclNode : public rclcpp::Node
{
public:
  MclNode()
  : rclcpp::Node("mcl")
  {
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");

    // Run the (expensive) measurement update only after the robot has actually moved.
    update_min_d_ = declare_parameter<double>("update_min_d", 0.2);
    update_min_a_ = declare_parameter<double>("update_min_a", 0.2);
    // How far into the future the published map->odom transform stays valid. Without this
    // the consumer's lookup at "now" fails between scans, which looks like a TF dropout.
    transform_tolerance_ = declare_parameter<double>("transform_tolerance", 0.2);
    const double tf_publish_rate = declare_parameter<double>("tf_publish_rate", 20.0);

    config_ = readFilterConfig();

    set_initial_pose_ = declare_parameter<bool>("set_initial_pose", true);
    const auto initial_pose = declare_parameter<std::vector<double>>(
      "initial_pose", {1.0, 1.0, 0.0});
    if (initial_pose.size() != 3) {
      throw std::runtime_error("'initial_pose' must have 3 entries [x, y, yaw]");
    }
    initial_pose_ = {initial_pose[0], initial_pose[1], initial_pose[2]};
    initial_cov_xy_ = declare_parameter<double>("initial_pose_std_xy", 0.25);
    initial_cov_theta_ = declare_parameter<double>("initial_pose_std_theta", 0.1);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    rclcpp::QoS map_qos(1);
    map_qos.transient_local().reliable();
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", map_qos,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {onMap(*msg);});
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {onScan(*msg);});
    initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "initialpose", 10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
        onInitialPose(*msg);
      });

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("amcl_pose", 10);
    cloud_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("particle_cloud", 10);

    // Re-send the latest correction on a timer so TF never goes stale between scans.
    tf_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / tf_publish_rate), [this] {republishTransform();});

    RCLCPP_INFO(
      get_logger(), "MCL waiting for a map on '%s'; %s",
      map_sub_->get_topic_name(),
      set_initial_pose_ ? "will start from the configured initial pose" :
      "will start with global localization");
  }

private:
  autonav::ParticleFilterConfig readFilterConfig()
  {
    autonav::ParticleFilterConfig c;
    c.min_particles =
      static_cast<std::size_t>(declare_parameter<int>("min_particles", 500));
    c.max_particles =
      static_cast<std::size_t>(declare_parameter<int>("max_particles", 3000));
    if (c.min_particles == 0 || c.min_particles > c.max_particles) {
      throw std::runtime_error("Require 0 < min_particles <= max_particles");
    }
    c.kld_err = declare_parameter<double>("kld_err", c.kld_err);
    c.kld_z = declare_parameter<double>("kld_z", c.kld_z);
    c.kld_bin_xy = declare_parameter<double>("kld_bin_xy", c.kld_bin_xy);
    c.kld_bin_theta = declare_parameter<double>("kld_bin_theta", c.kld_bin_theta);
    c.alpha1 = declare_parameter<double>("alpha1", c.alpha1);
    c.alpha2 = declare_parameter<double>("alpha2", c.alpha2);
    c.alpha3 = declare_parameter<double>("alpha3", c.alpha3);
    c.alpha4 = declare_parameter<double>("alpha4", c.alpha4);
    c.sigma_hit = declare_parameter<double>("sigma_hit", c.sigma_hit);
    c.z_hit = declare_parameter<double>("z_hit", c.z_hit);
    c.z_rand = declare_parameter<double>("z_rand", c.z_rand);
    c.max_obstacle_distance =
      declare_parameter<double>("max_obstacle_distance", c.max_obstacle_distance);
    c.max_beams = static_cast<std::size_t>(declare_parameter<int>("max_beams", 60));
    c.likelihood_exponent =
      declare_parameter<double>("likelihood_exponent", c.likelihood_exponent);
    c.resample_threshold = declare_parameter<double>("resample_threshold", c.resample_threshold);
    c.alpha_slow = declare_parameter<double>("alpha_slow", c.alpha_slow);
    c.alpha_fast = declare_parameter<double>("alpha_fast", c.alpha_fast);
    c.seed = static_cast<std::uint32_t>(declare_parameter<int>("seed", 42));
    return c;
  }

  void onMap(const nav_msgs::msg::OccupancyGrid & msg)
  {
    autonav::OccupancyGrid grid;
    try {
      grid = gridFromMsg(msg);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Ignoring unusable map: %s", e.what());
      return;
    }

    const std::lock_guard<std::mutex> lock(mutex_);
    if (!filter_) {
      // Building the likelihood field is the expensive part, so do it once here.
      filter_ = std::make_unique<autonav::ParticleFilter>(config_, std::move(grid));
    } else {
      filter_->setMap(std::move(grid));
    }
    initialiseFilterLocked();
    have_odom_prev_ = false;
    RCLCPP_INFO(
      get_logger(), "Map received (%ux%u); filter initialised", msg.info.width, msg.info.height);
  }

  /// Seed the particle set. Caller holds mutex_.
  void initialiseFilterLocked()
  {
    if (set_initial_pose_) {
      filter_->initializeGaussian(initial_pose_, initial_cov_xy_, initial_cov_theta_);
    } else {
      filter_->initializeUniform();
    }
  }

  void onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
  {
    if (msg.header.frame_id != global_frame_ && !msg.header.frame_id.empty()) {
      RCLCPP_WARN(
        get_logger(), "Ignoring initial pose in frame '%s'; expected '%s'",
        msg.header.frame_id.c_str(), global_frame_.c_str());
      return;
    }
    const auto pose = poseFromMsg(msg.pose.pose);
    const auto cov = covarianceFromMsg(msg.pose.covariance);
    // RViz sends a covariance, not a std-dev; fall back to the configured spread if it is zero.
    const double std_xy = cov(0, 0) > 0.0 ? std::sqrt(cov(0, 0)) : initial_cov_xy_;
    const double std_theta = cov(2, 2) > 0.0 ? std::sqrt(cov(2, 2)) : initial_cov_theta_;

    const std::lock_guard<std::mutex> lock(mutex_);
    if (!filter_) {
      // No map yet: remember it so the pose survives until the map arrives.
      initial_pose_ = pose;
      initial_cov_xy_ = std_xy;
      initial_cov_theta_ = std_theta;
      set_initial_pose_ = true;
      return;
    }
    filter_->initializeGaussian(pose, std_xy, std_theta);
    have_odom_prev_ = false;
    RCLCPP_INFO(
      get_logger(), "Re-initialised at (%.2f, %.2f, %.2f rad)", pose.x, pose.y, pose.theta);
  }

  /// Look up the laser's mounting pose on the robot. It is a fixed joint, so cache it.
  bool laserMount(const std::string & laser_frame, autonav::Pose2D & out)
  {
    if (laser_frame_ == laser_frame) {
      out = laser_in_base_;
      return true;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(
        base_frame_, laser_frame, tf2::TimePointZero, tf2::durationFromSec(0.5));
      laser_in_base_ = {
        tf.transform.translation.x, tf.transform.translation.y,
        yawFromQuaternion(tf.transform.rotation)};
      laser_frame_ = laser_frame;
      out = laser_in_base_;
      RCLCPP_INFO(
        get_logger(), "Laser '%s' mounted at (%.3f, %.3f, %.3f rad) on '%s'",
        laser_frame.c_str(), laser_in_base_.x, laser_in_base_.y, laser_in_base_.theta,
        base_frame_.c_str());
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "No %s -> %s transform yet: %s", base_frame_.c_str(),
        laser_frame.c_str(), e.what());
      return false;
    }
  }

  void onScan(const sensor_msgs::msg::LaserScan & msg)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!filter_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for a map");
      return;
    }

    autonav::Pose2D laser_in_base;
    if (!laserMount(msg.header.frame_id, laser_in_base)) {
      return;
    }

    // Where odometry thinks the robot is, at the moment the scan was taken.
    autonav::Pose2D odom_pose;
    try {
      const auto tf = tf_buffer_->lookupTransform(
        odom_frame_, base_frame_, msg.header.stamp, tf2::durationFromSec(0.1));
      odom_pose = {
        tf.transform.translation.x, tf.transform.translation.y,
        yawFromQuaternion(tf.transform.rotation)};
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "No %s -> %s transform at the scan time: %s",
        odom_frame_.c_str(), base_frame_.c_str(), e.what());
      return;
    }

    if (!have_odom_prev_) {
      odom_prev_ = odom_pose;
      last_odom_pose_ = odom_pose;  // publishResultsLocked derives map->odom from this
      have_odom_prev_ = true;
      publishResultsLocked(msg.header.stamp, filter_->estimate(), filter_->covariance());
      return;
    }

    // Only pay for a filter cycle once the robot has moved far enough to learn anything.
    const auto delta = autonav::between(odom_prev_, odom_pose);
    const double moved = std::hypot(delta.x, delta.y);
    const double turned = std::abs(delta.theta);
    if (moved < update_min_d_ && turned < update_min_a_) {
      return;  // the timer keeps the existing correction alive
    }

    filter_->predict(odom_prev_, odom_pose);
    filter_->update(scanFromMsg(msg), laser_in_base);
    // estimate() must be read before resampling, while the weights still carry the measurement.
    const auto estimate = filter_->estimate();
    const auto covariance = filter_->covariance();
    const bool resampled = filter_->resampleIfNeeded();
    odom_prev_ = odom_pose;

    last_odom_pose_ = odom_pose;
    publishResultsLocked(msg.header.stamp, estimate, covariance);

    RCLCPP_DEBUG(
      get_logger(), "N=%zu N_eff=%.0f%s inject=%.3f pose=(%.2f, %.2f, %.2f)",
      filter_->particles().size(), filter_->effectiveSampleSize(),
      resampled ? " resampled" : "", filter_->injectionProbability(), estimate.x, estimate.y,
      estimate.theta);
  }

  /// Publish the pose, the cloud and the map->odom correction. Caller holds mutex_.
  void publishResultsLocked(
    const rclcpp::Time & stamp, const autonav::Pose2D & estimate,
    const Eigen::Matrix3d & covariance)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
    pose_msg.header.stamp = stamp;
    pose_msg.header.frame_id = global_frame_;
    pose_msg.pose.pose = poseToMsg(estimate);
    covarianceToMsg(covariance, pose_msg.pose.covariance);
    pose_pub_->publish(pose_msg);

    if (cloud_pub_->get_subscription_count() > 0) {
      geometry_msgs::msg::PoseArray cloud;
      cloud.header = pose_msg.header;
      cloud.poses.reserve(filter_->particles().size());
      for (const auto & particle : filter_->particles()) {
        cloud.poses.push_back(poseToMsg(particle.pose));
      }
      cloud_pub_->publish(cloud);
    }

    // map -> odom is the correction that takes the odometry estimate onto the map estimate:
    //   T_map_odom = T_map_base * inverse(T_odom_base)
    map_to_odom_ = autonav::compose(estimate, autonav::inverse(last_odom_pose_));
    have_correction_ = true;
    sendTransform(stamp);
  }

  void sendTransform(const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::TransformStamped tf;
    // Post-date the transform so lookups at "now" succeed until the next scan arrives.
    tf.header.stamp = stamp + rclcpp::Duration::from_seconds(transform_tolerance_);
    tf.header.frame_id = global_frame_;
    tf.child_frame_id = odom_frame_;
    tf.transform.translation.x = map_to_odom_.x;
    tf.transform.translation.y = map_to_odom_.y;
    tf.transform.rotation = quaternionFromYaw(map_to_odom_.theta);
    broadcaster_->sendTransform(tf);
    last_tf_stamp_ = stamp;
  }

  void republishTransform()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (have_correction_) {
      sendTransform(now());
    }
  }

  std::string global_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  double update_min_d_{0.2};
  double update_min_a_{0.2};
  double transform_tolerance_{0.2};

  autonav::ParticleFilterConfig config_;
  bool set_initial_pose_{true};
  autonav::Pose2D initial_pose_;
  double initial_cov_xy_{0.25};
  double initial_cov_theta_{0.1};

  std::mutex mutex_;
  std::unique_ptr<autonav::ParticleFilter> filter_;
  bool have_odom_prev_{false};
  autonav::Pose2D odom_prev_;
  autonav::Pose2D last_odom_pose_;
  autonav::Pose2D map_to_odom_;
  bool have_correction_{false};
  rclcpp::Time last_tf_stamp_;
  std::string laser_frame_;
  autonav::Pose2D laser_in_base_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    initial_pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr cloud_pub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
};

}  // namespace autonav_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<autonav_localization::MclNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mcl"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
