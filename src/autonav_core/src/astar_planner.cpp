#include "autonav_core/astar_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <queue>

namespace autonav
{

const char * toString(PlanStatus status)
{
  switch (status) {
    case PlanStatus::kSuccess: return "success";
    case PlanStatus::kStartOutOfBounds: return "start outside map";
    case PlanStatus::kGoalOutOfBounds: return "goal outside map";
    case PlanStatus::kStartBlocked: return "start in collision";
    case PlanStatus::kGoalBlocked: return "goal in collision";
    case PlanStatus::kNoPath: return "no path exists";
    case PlanStatus::kExpansionLimit: return "expansion limit reached";
  }
  return "unknown";
}

AStarPlanner::AStarPlanner(const AStarConfig & config)
: config_(config) {}

bool AStarPlanner::traversable(const CostGrid & grid, int x, int y) const
{
  if (!grid.inBounds(x, y)) {
    return false;
  }
  const std::uint8_t c = grid.at(x, y);
  if (c == cost::kUnknown) {
    return config_.allow_unknown;
  }
  return c < config_.obstacle_cost;
}

double AStarPlanner::cellCostFactor(std::uint8_t c) const
{
  // Unknown cells (only reachable when allow_unknown) are priced like free space.
  const double normalized = c == cost::kUnknown ? 0.0 : static_cast<double>(c) / cost::kMaxNonObstacle;
  return 1.0 + config_.cost_weight * normalized;
}

namespace
{

constexpr double kSqrt2 = 1.41421356237309504880;

/// Octile distance: exact shortest path length on an empty 8-connected grid.
/// Admissible and consistent because every step costs at least its length (cost factor >= 1).
double octile(int x0, int y0, int x1, int y1)
{
  const int dx = std::abs(x1 - x0);
  const int dy = std::abs(y1 - y0);
  return static_cast<double>(dx + dy) + (kSqrt2 - 2.0) * static_cast<double>(std::min(dx, dy));
}

struct Neighbor
{
  int dx;
  int dy;
  double length;
};

constexpr Neighbor kNeighbors[8] = {
  {1, 0, 1.0}, {-1, 0, 1.0}, {0, 1, 1.0}, {0, -1, 1.0},
  {1, 1, kSqrt2}, {1, -1, kSqrt2}, {-1, 1, kSqrt2}, {-1, -1, kSqrt2},
};

struct OpenNode
{
  double f;
  double g;
  int index;
};

/// Min-heap on f. Ties are broken towards the larger g (deeper node, closer to the goal),
/// which noticeably reduces expansions on open grids where many nodes share the same f.
struct OpenNodeCompare
{
  bool operator()(const OpenNode & a, const OpenNode & b) const
  {
    if (a.f != b.f) {
      return a.f > b.f;
    }
    return a.g < b.g;
  }
};

}  // namespace

PlanResult AStarPlanner::plan(const CostGrid & grid, GridCell start, GridCell goal) const
{
  PlanResult result;
  if (!grid.inBounds(start.x, start.y)) {
    result.status = PlanStatus::kStartOutOfBounds;
    return result;
  }
  if (!grid.inBounds(goal.x, goal.y)) {
    result.status = PlanStatus::kGoalOutOfBounds;
    return result;
  }
  if (!traversable(grid, start.x, start.y)) {
    result.status = PlanStatus::kStartBlocked;
    return result;
  }
  if (!traversable(grid, goal.x, goal.y)) {
    result.status = PlanStatus::kGoalBlocked;
    return result;
  }
  if (start == goal) {
    result.status = PlanStatus::kSuccess;
    result.path = {start};
    return result;
  }

  const int w = grid.width;
  const std::size_t n = static_cast<std::size_t>(w) * static_cast<std::size_t>(grid.height);
  const auto to_index = [w](int x, int y) {return y * w + x;};

  std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
  std::vector<int> parent(n, -1);
  std::vector<bool> closed(n, false);
  std::priority_queue<OpenNode, std::vector<OpenNode>, OpenNodeCompare> open;

  const int start_index = to_index(start.x, start.y);
  const int goal_index = to_index(goal.x, goal.y);
  g_score[start_index] = 0.0;
  open.push({octile(start.x, start.y, goal.x, goal.y), 0.0, start_index});

  while (!open.empty()) {
    const OpenNode current = open.top();
    open.pop();
    if (closed[current.index]) {
      continue;  // stale duplicate: this node was already expanded with a lower g
    }
    closed[current.index] = true;
    ++result.expansions;

    if (current.index == goal_index) {
      for (int i = goal_index; i != -1; i = parent[i]) {
        result.path.push_back({i % w, i / w});
      }
      std::reverse(result.path.begin(), result.path.end());
      result.cost = current.g;
      result.status = PlanStatus::kSuccess;
      return result;
    }
    if (config_.max_expansions > 0 && result.expansions >= config_.max_expansions) {
      result.status = PlanStatus::kExpansionLimit;
      return result;
    }

    const int cx = current.index % w;
    const int cy = current.index / w;
    for (const auto & nb : kNeighbors) {
      const bool diagonal = nb.dx != 0 && nb.dy != 0;
      if (diagonal && !config_.allow_diagonal) {
        continue;
      }
      const int nx = cx + nb.dx;
      const int ny = cy + nb.dy;
      if (!traversable(grid, nx, ny)) {
        continue;
      }
      const int ni = to_index(nx, ny);
      if (closed[ni]) {
        continue;
      }
      // No corner cutting: a diagonal move needs both adjacent side cells to be free.
      if (diagonal && (!traversable(grid, cx + nb.dx, cy) || !traversable(grid, cx, cy + nb.dy))) {
        continue;
      }
      const double tentative_g = current.g + nb.length * cellCostFactor(grid.at(nx, ny));
      if (tentative_g < g_score[ni]) {
        g_score[ni] = tentative_g;
        parent[ni] = current.index;
        open.push({tentative_g + octile(nx, ny, goal.x, goal.y), tentative_g, ni});
      }
    }
  }

  result.status = PlanStatus::kNoPath;
  return result;
}

std::vector<Point2D> smoothPath(
  const std::vector<GridCell> & path, const CostGrid & grid, std::uint8_t obstacle_cost,
  const SmootherConfig & config)
{
  std::vector<Point2D> original;
  original.reserve(path.size());
  for (const auto & c : path) {
    original.push_back({static_cast<double>(c.x), static_cast<double>(c.y)});
  }
  if (original.size() < 3) {
    return original;
  }

  const auto in_collision = [&](const Point2D & p) {
      const int x = static_cast<int>(std::lround(p.x));
      const int y = static_cast<int>(std::lround(p.y));
      if (!grid.inBounds(x, y)) {
        return true;
      }
      const std::uint8_t c = grid.at(x, y);
      return c != cost::kUnknown && c >= obstacle_cost;
    };

  std::vector<Point2D> smooth = original;
  for (int iter = 0; iter < config.max_iterations; ++iter) {
    double change = 0.0;
    for (std::size_t i = 1; i + 1 < smooth.size(); ++i) {
      // Gradient step on  w_data * |y_i - x_i|^2 + w_smooth * |y_{i-1} - 2 y_i + y_{i+1}|^2.
      Point2D candidate = smooth[i];
      candidate.x += config.weight_data * (original[i].x - smooth[i].x) +
        config.weight_smooth * (smooth[i - 1].x + smooth[i + 1].x - 2.0 * smooth[i].x);
      candidate.y += config.weight_data * (original[i].y - smooth[i].y) +
        config.weight_smooth * (smooth[i - 1].y + smooth[i + 1].y - 2.0 * smooth[i].y);
      if (in_collision(candidate)) {
        continue;  // never pull a point into an obstacle
      }
      change += std::abs(candidate.x - smooth[i].x) + std::abs(candidate.y - smooth[i].y);
      smooth[i] = candidate;
    }
    if (change < config.tolerance) {
      break;
    }
  }
  return smooth;
}

}  // namespace autonav
