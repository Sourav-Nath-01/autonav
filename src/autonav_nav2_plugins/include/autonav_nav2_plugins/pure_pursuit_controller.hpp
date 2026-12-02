// nav2_core::Controller adapter for autonav::PurePursuit.
//
// The control law, the adaptive lookahead and the speed regulation live in autonav_core and
// are unit-tested there in closed loop without ROS. What is left here is lifecycle plumbing,
// the TF hop that puts the plan in the robot's frame, the speed-limit interface Nav2 expects,
// and the RViz publishers that make the lookahead point visible.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <nav2_core/controller.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <tf2_ros/buffer.h>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/path.hpp>

#include "autonav_core/pure_pursuit.hpp"
#include "autonav_nav2_plugins/conversions.hpp"

namespace autonav_nav2_plugins
{

class PurePursuitController : public nav2_core::Controller
{
public:
  PurePursuitController() = default;
  ~PurePursuitController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  void reset() override;

private:
  /// Robot pose expressed in the current plan's frame. Throws ControllerTFError.
  autonav::Pose2D robotPoseInPlanFrame(const geometry_msgs::msg::PoseStamped & pose) const;

  void publishDebug(
    const geometry_msgs::msg::PoseStamped & pose,
    const std::vector<autonav::Point2D> & plan_in_robot_frame,
    const autonav::PurePursuitOutput & output) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::string name_;
  rclcpp::Logger logger_{rclcpp::get_logger("PurePursuitController")};
  rclcpp::Clock::SharedPtr clock_;

  std::unique_ptr<autonav::PurePursuit> controller_;
  /// Cruise speed as configured, kept so setSpeedLimit() can be undone by a 0 / 100 % limit.
  autonav::PurePursuitConfig base_config_;
  nav_msgs::msg::Path global_plan_;
  double transform_tolerance_{0.2};

  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> local_plan_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PointStamped>>
    lookahead_pub_;
};

}  // namespace autonav_nav2_plugins
