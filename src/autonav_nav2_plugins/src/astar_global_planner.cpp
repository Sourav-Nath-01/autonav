#include "autonav_nav2_plugins/astar_global_planner.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <unordered_set>

#include <nav2_core/planner_exceptions.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/LinearMath/Quaternion.hpp>

namespace autonav_nav2_plugins
{
namespace
{

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

void AStarGlobalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = parent.lock();
  if (!node) {
    throw nav2_core::PlannerException("Could not lock the lifecycle node while configuring");
  }
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();
  logger_ = node->get_logger();

  using nav2_util::declare_parameter_if_not_declared;
  const auto prefix = name_ + ".";

  declare_parameter_if_not_declared(
    node, prefix + "allow_unknown", rclcpp::ParameterValue(false));
  declare_parameter_if_not_declared(
    node, prefix + "allow_diagonal", rclcpp::ParameterValue(true));
  // Step cost = distance * (1 + cost_weight * cell_cost / 252). 0 gives the shortest path;
  // larger values buy clearance from obstacles at the price of path length.
  declare_parameter_if_not_declared(
    node, prefix + "cost_weight", rclcpp::ParameterValue(3.0));
  // 253 is the inscribed-radius cost: the robot's footprint touches an obstacle there.
  declare_parameter_if_not_declared(
    node, prefix + "obstacle_cost", rclcpp::ParameterValue(253));
  // A 304x224 costmap is ~68k cells, so this only trips on a pathological search.
  declare_parameter_if_not_declared(
    node, prefix + "max_expansions", rclcpp::ParameterValue(500000));
  declare_parameter_if_not_declared(
    node, prefix + "use_smoother", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, prefix + "smoother_weight_data", rclcpp::ParameterValue(0.2));
  declare_parameter_if_not_declared(
    node, prefix + "smoother_weight_smooth", rclcpp::ParameterValue(0.3));
  declare_parameter_if_not_declared(
    node, prefix + "smoother_max_iterations", rclcpp::ParameterValue(500));
  // If the requested goal cell is blocked (inflation around a rack, say), accept the nearest
  // free cell within this radius instead of failing the whole navigation action.
  declare_parameter_if_not_declared(
    node, prefix + "goal_tolerance", rclcpp::ParameterValue(0.25));

  astar_config_.allow_unknown = node->get_parameter(prefix + "allow_unknown").as_bool();
  astar_config_.allow_diagonal = node->get_parameter(prefix + "allow_diagonal").as_bool();
  astar_config_.cost_weight = node->get_parameter(prefix + "cost_weight").as_double();
  astar_config_.obstacle_cost = static_cast<std::uint8_t>(
    std::clamp<int>(node->get_parameter(prefix + "obstacle_cost").as_int(), 1, 255));
  astar_config_.max_expansions = static_cast<std::size_t>(
    std::max<int>(0, node->get_parameter(prefix + "max_expansions").as_int()));

  use_smoother_ = node->get_parameter(prefix + "use_smoother").as_bool();
  smoother_config_.weight_data =
    node->get_parameter(prefix + "smoother_weight_data").as_double();
  smoother_config_.weight_smooth =
    node->get_parameter(prefix + "smoother_weight_smooth").as_double();
  smoother_config_.max_iterations = static_cast<int>(
    node->get_parameter(prefix + "smoother_max_iterations").as_int());
  goal_tolerance_ = node->get_parameter(prefix + "goal_tolerance").as_double();

  RCLCPP_INFO(
    logger_, "Configured %s: cost_weight=%.2f obstacle_cost=%u smoother=%s tolerance=%.2f m",
    name_.c_str(), astar_config_.cost_weight,
    static_cast<unsigned>(astar_config_.obstacle_cost), use_smoother_ ? "on" : "off",
    goal_tolerance_);
}

void AStarGlobalPlanner::cleanup()
{
  RCLCPP_INFO(logger_, "Cleaning up %s", name_.c_str());
  costmap_ = nullptr;
  costmap_ros_.reset();
  tf_.reset();
}

void AStarGlobalPlanner::activate()
{
  RCLCPP_INFO(logger_, "Activating %s", name_.c_str());
}

void AStarGlobalPlanner::deactivate()
{
  RCLCPP_INFO(logger_, "Deactivating %s", name_.c_str());
}

autonav::CostGrid AStarGlobalPlanner::extractCostGrid() const
{
  autonav::CostGrid grid;
  grid.width = static_cast<int>(costmap_->getSizeInCellsX());
  grid.height = static_cast<int>(costmap_->getSizeInCellsY());
  const auto * chars = costmap_->getCharMap();
  // Both are row-major with index = y * width + x, so this is a straight copy.
  grid.costs.assign(
    chars, chars + static_cast<std::size_t>(grid.width) * static_cast<std::size_t>(grid.height));
  return grid;
}

bool AStarGlobalPlanner::traversable(
  const autonav::CostGrid & grid, const autonav::GridCell & cell) const
{
  if (!grid.inBounds(cell.x, cell.y)) {
    return false;
  }
  const auto cost = grid.at(cell.x, cell.y);
  if (cost == autonav::cost::kUnknown) {
    return astar_config_.allow_unknown;
  }
  return cost < astar_config_.obstacle_cost;
}

bool AStarGlobalPlanner::findFreeCellNear(
  const autonav::CostGrid & grid, autonav::GridCell cell, autonav::GridCell & out) const
{
  if (traversable(grid, cell)) {
    out = cell;
    return true;
  }
  const int radius = static_cast<int>(std::ceil(goal_tolerance_ / costmap_->getResolution()));
  if (radius <= 0) {
    return false;
  }

  // Breadth-first so the first hit really is the nearest free cell in cell-count terms.
  std::deque<autonav::GridCell> queue{cell};
  std::unordered_set<long long> seen;
  const auto key = [&grid](const autonav::GridCell & c) {
      return static_cast<long long>(c.y) * grid.width + c.x;
    };
  seen.insert(key(cell));

  while (!queue.empty()) {
    const auto current = queue.front();
    queue.pop_front();
    for (const auto & step : {autonav::GridCell{1, 0}, autonav::GridCell{-1, 0},
        autonav::GridCell{0, 1}, autonav::GridCell{0, -1}})
    {
      const autonav::GridCell next{current.x + step.x, current.y + step.y};
      if (std::abs(next.x - cell.x) > radius || std::abs(next.y - cell.y) > radius) {
        continue;
      }
      if (!grid.inBounds(next.x, next.y) || !seen.insert(key(next)).second) {
        continue;
      }
      if (traversable(grid, next)) {
        out = next;
        return true;
      }
      queue.push_back(next);
    }
  }
  return false;
}

nav_msgs::msg::Path AStarGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  if (!costmap_) {
    throw nav2_core::PlannerException("createPlan called before configure()");
  }
  if (start.header.frame_id != global_frame_) {
    throw nav2_core::PlannerException(
      "Start pose is in frame '" + start.header.frame_id + "' but the costmap is in '" +
      global_frame_ + "'");
  }
  if (goal.header.frame_id != global_frame_) {
    throw nav2_core::PlannerException(
      "Goal pose is in frame '" + goal.header.frame_id + "' but the costmap is in '" +
      global_frame_ + "'");
  }
  // The A* search is not interruptible, so cancellation is honoured either side of it.
  // A full-costmap search here takes single-digit milliseconds, so the latency is not an
  // issue in practice; a much larger map would want a cancellable search loop.
  if (cancel_checker && cancel_checker()) {
    throw nav2_core::PlannerCancelled("Cancelled before planning started");
  }

  autonav::CostGrid grid;
  double resolution = 0.0;
  GridGeometry geometry;
  autonav::GridCell start_cell{};
  autonav::GridCell goal_cell{};
  {
    // Hold the costmap lock only while copying out of it, not during the search.
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    resolution = costmap_->getResolution();
    geometry = {resolution, costmap_->getOriginX(), costmap_->getOriginY()};
    grid = extractCostGrid();

    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, mx, my)) {
      throw nav2_core::StartOutsideMapBounds(
        "Start (" + std::to_string(start.pose.position.x) + ", " +
        std::to_string(start.pose.position.y) + ") is outside the costmap");
    }
    start_cell = {static_cast<int>(mx), static_cast<int>(my)};

    if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, mx, my)) {
      throw nav2_core::GoalOutsideMapBounds(
        "Goal (" + std::to_string(goal.pose.position.x) + ", " +
        std::to_string(goal.pose.position.y) + ") is outside the costmap");
    }
    goal_cell = {static_cast<int>(mx), static_cast<int>(my)};
  }

  if (!traversable(grid, start_cell)) {
    throw nav2_core::StartOccupied("The robot is standing on a lethal or inflated cell");
  }
  // A goal nudged by inflation is the common case and should not fail the action.
  autonav::GridCell adjusted_goal{};
  if (!findFreeCellNear(grid, goal_cell, adjusted_goal)) {
    throw nav2_core::GoalOccupied(
      "The goal and everything within " + std::to_string(goal_tolerance_) +
      " m of it is blocked");
  }
  if (adjusted_goal != goal_cell) {
    RCLCPP_WARN(
      logger_, "Goal cell (%d, %d) is blocked; planning to the nearest free cell (%d, %d)",
      goal_cell.x, goal_cell.y, adjusted_goal.x, adjusted_goal.y);
  }

  const autonav::AStarPlanner planner(astar_config_);
  const auto result = planner.plan(grid, start_cell, adjusted_goal);

  if (result.status != autonav::PlanStatus::kSuccess) {
    const std::string detail =
      std::string(autonav::toString(result.status)) + " after " +
      std::to_string(result.expansions) + " expansions";
    switch (result.status) {
      case autonav::PlanStatus::kStartBlocked:
        throw nav2_core::StartOccupied(detail);
      case autonav::PlanStatus::kGoalBlocked:
        throw nav2_core::GoalOccupied(detail);
      case autonav::PlanStatus::kStartOutOfBounds:
        throw nav2_core::StartOutsideMapBounds(detail);
      case autonav::PlanStatus::kGoalOutOfBounds:
        throw nav2_core::GoalOutsideMapBounds(detail);
      default:
        throw nav2_core::NoValidPathCouldBeFound(detail);
    }
  }
  if (cancel_checker && cancel_checker()) {
    throw nav2_core::PlannerCancelled("Cancelled after planning completed");
  }

  // Convert the cell path to continuous cell coordinates, optionally smoothing it first.
  std::vector<autonav::Point2D> points;
  if (use_smoother_) {
    points = autonav::smoothPath(
      result.path, grid, astar_config_.obstacle_cost, smoother_config_);
  } else {
    points.reserve(result.path.size());
    for (const auto & cell : result.path) {
      points.push_back({static_cast<double>(cell.x), static_cast<double>(cell.y)});
    }
  }

  auto path = buildPath(
    points, geometry, global_frame_, goal.header.stamp, yawOf(goal.pose.orientation));

  RCLCPP_DEBUG(
    logger_, "Planned %zu poses (%.2f m of path) in %zu expansions, cost %.1f",
    path.poses.size(), static_cast<double>(result.path.size()) * resolution, result.expansions,
    result.cost);
  return path;
}

}  // namespace autonav_nav2_plugins

PLUGINLIB_EXPORT_CLASS(autonav_nav2_plugins::AStarGlobalPlanner, nav2_core::GlobalPlanner)
