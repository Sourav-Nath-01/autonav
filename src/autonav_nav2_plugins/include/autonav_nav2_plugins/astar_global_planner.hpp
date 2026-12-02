// nav2_core::GlobalPlanner adapter for autonav::AStarPlanner.
//
// The search, the cost model and the smoother all live in autonav_core and are unit-tested
// there without ROS. What is left here is lifecycle plumbing, parameter handling, costmap
// extraction and mapping failures onto the nav2_core exception types that the Nav2 behaviour
// tree knows how to react to.
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <nav2_core/global_planner.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

#include "autonav_core/astar_planner.hpp"
#include "autonav_nav2_plugins/conversions.hpp"

namespace autonav_nav2_plugins
{

class AStarGlobalPlanner : public nav2_core::GlobalPlanner
{
public:
  AStarGlobalPlanner() = default;
  ~AStarGlobalPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override;

private:
  /// Copy the costmap's cost array into the plain CostGrid that autonav_core consumes.
  /// The caller must already hold the costmap mutex.
  autonav::CostGrid extractCostGrid() const;

  /// Nearest traversable cell to `cell` within `goal_tolerance_`, breadth-first.
  /// Returns false when everything inside the tolerance is blocked.
  bool findFreeCellNear(
    const autonav::CostGrid & grid, autonav::GridCell cell, autonav::GridCell & out) const;

  bool traversable(const autonav::CostGrid & grid, const autonav::GridCell & cell) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::string name_;
  std::string global_frame_;
  rclcpp::Logger logger_{rclcpp::get_logger("AStarGlobalPlanner")};

  autonav::AStarConfig astar_config_;
  autonav::SmootherConfig smoother_config_;
  bool use_smoother_{true};
  double goal_tolerance_{0.25};
};

}  // namespace autonav_nav2_plugins
