#include "autonav_nav2_plugins/pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>

#include <nav2_core/controller_exceptions.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace autonav_nav2_plugins
{

void PurePursuitController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = parent.lock();
  if (!node) {
    throw nav2_core::ControllerException("Could not lock the lifecycle node while configuring");
  }
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  using nav2_util::declare_parameter_if_not_declared;
  const auto prefix = name_ + ".";
  const autonav::PurePursuitConfig d;

  declare_parameter_if_not_declared(
    node, prefix + "desired_linear_vel", rclcpp::ParameterValue(d.desired_linear_vel));
  declare_parameter_if_not_declared(
    node, prefix + "max_angular_vel", rclcpp::ParameterValue(d.max_angular_vel));
  declare_parameter_if_not_declared(
    node, prefix + "lookahead_time", rclcpp::ParameterValue(d.lookahead_time));
  declare_parameter_if_not_declared(
    node, prefix + "min_lookahead_dist", rclcpp::ParameterValue(d.min_lookahead_dist));
  declare_parameter_if_not_declared(
    node, prefix + "max_lookahead_dist", rclcpp::ParameterValue(d.max_lookahead_dist));
  declare_parameter_if_not_declared(
    node, prefix + "rotate_to_heading_angle", rclcpp::ParameterValue(d.rotate_to_heading_angle));
  declare_parameter_if_not_declared(
    node, prefix + "rotate_to_heading_angular_vel",
    rclcpp::ParameterValue(d.rotate_to_heading_angular_vel));
  declare_parameter_if_not_declared(
    node, prefix + "curvature_slowdown_radius",
    rclcpp::ParameterValue(d.curvature_slowdown_radius));
  declare_parameter_if_not_declared(
    node, prefix + "approach_slowdown_dist", rclcpp::ParameterValue(d.approach_slowdown_dist));
  declare_parameter_if_not_declared(
    node, prefix + "min_linear_vel", rclcpp::ParameterValue(d.min_linear_vel));
  declare_parameter_if_not_declared(
    node, prefix + "transform_tolerance", rclcpp::ParameterValue(0.2));

  base_config_.desired_linear_vel = node->get_parameter(prefix + "desired_linear_vel").as_double();
  base_config_.max_angular_vel = node->get_parameter(prefix + "max_angular_vel").as_double();
  base_config_.lookahead_time = node->get_parameter(prefix + "lookahead_time").as_double();
  base_config_.min_lookahead_dist =
    node->get_parameter(prefix + "min_lookahead_dist").as_double();
  base_config_.max_lookahead_dist =
    node->get_parameter(prefix + "max_lookahead_dist").as_double();
  base_config_.rotate_to_heading_angle =
    node->get_parameter(prefix + "rotate_to_heading_angle").as_double();
  base_config_.rotate_to_heading_angular_vel =
    node->get_parameter(prefix + "rotate_to_heading_angular_vel").as_double();
  base_config_.curvature_slowdown_radius =
    node->get_parameter(prefix + "curvature_slowdown_radius").as_double();
  base_config_.approach_slowdown_dist =
    node->get_parameter(prefix + "approach_slowdown_dist").as_double();
  base_config_.min_linear_vel = node->get_parameter(prefix + "min_linear_vel").as_double();
  transform_tolerance_ = node->get_parameter(prefix + "transform_tolerance").as_double();

  controller_ = std::make_unique<autonav::PurePursuit>(base_config_);

  local_plan_pub_ = node->create_publisher<nav_msgs::msg::Path>("local_plan", 1);
  lookahead_pub_ = node->create_publisher<geometry_msgs::msg::PointStamped>("lookahead_point", 1);

  RCLCPP_INFO(
    logger_, "Configured %s: v=%.2f m/s, lookahead %.2f-%.2f m over %.2f s", name_.c_str(),
    base_config_.desired_linear_vel, base_config_.min_lookahead_dist,
    base_config_.max_lookahead_dist, base_config_.lookahead_time);
}

void PurePursuitController::cleanup()
{
  RCLCPP_INFO(logger_, "Cleaning up %s", name_.c_str());
  controller_.reset();
  local_plan_pub_.reset();
  lookahead_pub_.reset();
  tf_.reset();
  costmap_ros_.reset();
}

void PurePursuitController::activate()
{
  RCLCPP_INFO(logger_, "Activating %s", name_.c_str());
  local_plan_pub_->on_activate();
  lookahead_pub_->on_activate();
}

void PurePursuitController::deactivate()
{
  RCLCPP_INFO(logger_, "Deactivating %s", name_.c_str());
  local_plan_pub_->on_deactivate();
  lookahead_pub_->on_deactivate();
}

void PurePursuitController::reset()
{
  global_plan_.poses.clear();
}

void PurePursuitController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
}

void PurePursuitController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  autonav::PurePursuitConfig config = base_config_;
  // Nav2 signals "no limit" with NO_SPEED_LIMIT (0.0), which must restore the configured speed.
  if (speed_limit > 0.0) {
    config.desired_linear_vel = percentage
      ? base_config_.desired_linear_vel * speed_limit / 100.0
      : std::min(speed_limit, base_config_.desired_linear_vel);
    // The floor would otherwise override a speed limit below it.
    config.min_linear_vel = std::min(base_config_.min_linear_vel, config.desired_linear_vel);
  }
  controller_ = std::make_unique<autonav::PurePursuit>(config);
  RCLCPP_INFO(logger_, "Speed limit now %.2f m/s", config.desired_linear_vel);
}

autonav::Pose2D PurePursuitController::robotPoseInPlanFrame(
  const geometry_msgs::msg::PoseStamped & pose) const
{
  geometry_msgs::msg::PoseStamped in_plan_frame = pose;
  if (pose.header.frame_id != global_plan_.header.frame_id) {
    // One pose is cheaper to transform than the whole plan, and the result feeds the
    // unit-tested transformPlanToRobotFrame() helper directly.
    try {
      tf_->transform(
        pose, in_plan_frame, global_plan_.header.frame_id,
        tf2::durationFromSec(transform_tolerance_));
    } catch (const tf2::TransformException & e) {
      throw nav2_core::ControllerTFError(
        std::string("Could not transform the robot pose into the plan frame '") +
        global_plan_.header.frame_id + "': " + e.what());
    }
  }
  const auto & q = in_plan_frame.pose.orientation;
  return {
    in_plan_frame.pose.position.x, in_plan_frame.pose.position.y,
    std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
}

geometry_msgs::msg::TwistStamped PurePursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  // Nav2's controller server owns goal checking and stops calling us once the goal is
  // reached, so the checker is not needed here; the approach-slowdown logic inside
  // autonav::PurePursuit handles decelerating into the goal.
  (void)goal_checker;

  if (!controller_) {
    throw nav2_core::ControllerException("computeVelocityCommands called before configure()");
  }
  if (global_plan_.poses.empty()) {
    throw nav2_core::InvalidPath("Received an empty global plan");
  }

  const auto robot = robotPoseInPlanFrame(pose);
  const auto plan_in_robot_frame = transformPlanToRobotFrame(global_plan_, robot);
  if (plan_in_robot_frame.empty()) {
    throw nav2_core::InvalidPath("The global plan had no poses ahead of the robot");
  }

  const auto output = controller_->computeCommand(plan_in_robot_frame, velocity.linear.x);

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.frame_id = pose.header.frame_id;
  cmd.header.stamp = clock_->now();
  cmd.twist.linear.x = output.cmd.linear;
  cmd.twist.angular.z = output.cmd.angular;

  publishDebug(pose, plan_in_robot_frame, output);
  return cmd;
}

void PurePursuitController::publishDebug(
  const geometry_msgs::msg::PoseStamped & pose,
  const std::vector<autonav::Point2D> & plan_in_robot_frame,
  const autonav::PurePursuitOutput & output) const
{
  // Both are published in the robot's own frame, which is where the controller computed
  // them -- RViz resolves them through TF, so no inverse transform is needed here.
  const auto & base_frame = costmap_ros_->getBaseFrameID();

  if (lookahead_pub_->get_subscription_count() > 0) {
    geometry_msgs::msg::PointStamped point;
    point.header.frame_id = base_frame;
    point.header.stamp = pose.header.stamp;
    point.point.x = output.lookahead_point.x;
    point.point.y = output.lookahead_point.y;
    lookahead_pub_->publish(point);
  }

  if (local_plan_pub_->get_subscription_count() > 0) {
    nav_msgs::msg::Path path;
    path.header.frame_id = base_frame;
    path.header.stamp = pose.header.stamp;
    path.poses.reserve(plan_in_robot_frame.size());
    for (const auto & p : plan_in_robot_frame) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    local_plan_pub_->publish(path);
  }
}

}  // namespace autonav_nav2_plugins

PLUGINLIB_EXPORT_CLASS(autonav_nav2_plugins::PurePursuitController, nav2_core::Controller)
