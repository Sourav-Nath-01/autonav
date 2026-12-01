// Cost-aware A* global planner on an 8-connected grid, plus a collision-checked path smoother.
// The cost convention matches nav2_costmap_2d so the Nav2 plugin can pass costs straight through.
//
// Derivation and tuning notes: docs/astar_planner.md
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "autonav_core/geometry.hpp"
#include "autonav_core/occupancy_grid.hpp"

namespace autonav
{

/// Cost values used by nav2_costmap_2d.
namespace cost
{
constexpr std::uint8_t kFree = 0;
constexpr std::uint8_t kMaxNonObstacle = 252;
constexpr std::uint8_t kInscribed = 253;  ///< robot centre here => footprint touches an obstacle
constexpr std::uint8_t kLethal = 254;
constexpr std::uint8_t kUnknown = 255;
}  // namespace cost

/// A read-only grid of traversal costs (row-major, index = y * width + x).
struct CostGrid
{
  int width{0};
  int height{0};
  std::vector<std::uint8_t> costs;

  bool inBounds(int x, int y) const {return x >= 0 && y >= 0 && x < width && y < height;}
  std::uint8_t at(int x, int y) const
  {
    return costs[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
             static_cast<std::size_t>(x)];
  }
};

struct AStarConfig
{
  bool allow_diagonal{true};
  /// Plan through unknown space (cost 255) as if it were free.
  bool allow_unknown{false};
  /// Cells with cost >= obstacle_cost are not traversable (253 = inscribed).
  std::uint8_t obstacle_cost{cost::kInscribed};
  /// Step cost = distance * (1 + cost_weight * cell_cost / 252). 0 = shortest path,
  /// larger = keep further from obstacles at the price of a longer path.
  double cost_weight{3.0};
  /// Stop after this many node expansions (0 = no limit).
  std::size_t max_expansions{0};
};

enum class PlanStatus
{
  kSuccess,
  kStartOutOfBounds,
  kGoalOutOfBounds,
  kStartBlocked,
  kGoalBlocked,
  kNoPath,
  kExpansionLimit,
};

const char * toString(PlanStatus status);

struct PlanResult
{
  PlanStatus status{PlanStatus::kNoPath};
  std::vector<GridCell> path;  ///< start ... goal (inclusive) when successful
  double cost{0.0};            ///< total path cost (same units as the step cost)
  std::size_t expansions{0};   ///< number of nodes expanded (search effort)
};

class AStarPlanner
{
public:
  explicit AStarPlanner(const AStarConfig & config = AStarConfig{});

  PlanResult plan(const CostGrid & grid, GridCell start, GridCell goal) const;

  const AStarConfig & config() const {return config_;}

private:
  bool traversable(const CostGrid & grid, int x, int y) const;
  double cellCostFactor(std::uint8_t c) const;

  AStarConfig config_;
};

struct SmootherConfig
{
  double weight_data{0.2};    ///< pull towards the original A* points
  double weight_smooth{0.3};  ///< pull towards the neighbours' midpoint
  double tolerance{1e-4};     ///< stop when an iteration moves the path less than this (cells)
  int max_iterations{500};
};

/// Gradient-descent path smoothing on a path in continuous cell coordinates
/// (integer value = cell centre). End points are kept fixed. If any smoothed point would
/// land on an obstacle the corresponding original point is kept.
std::vector<Point2D> smoothPath(
  const std::vector<GridCell> & path, const CostGrid & grid, std::uint8_t obstacle_cost,
  const SmootherConfig & config = SmootherConfig{});

}  // namespace autonav
