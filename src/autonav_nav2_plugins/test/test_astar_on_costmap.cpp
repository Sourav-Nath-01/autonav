// Checks that autonav_core's grid conventions actually agree with nav2_costmap_2d's.
//
// This is where a silent bug would live: both types are "row-major with an origin", but if
// the row order, the cell-centre offset or the cost thresholds disagreed by one, the planner
// would still return a plausible-looking path that is offset from the real obstacles. These
// tests build a real Costmap2D, copy it the way the plugin does, and compare against the
// costmap's own coordinate conversions.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>

#include "autonav_core/astar_planner.hpp"
#include "autonav_nav2_plugins/conversions.hpp"

using autonav::AStarConfig;
using autonav::AStarPlanner;
using autonav::CostGrid;
using autonav::GridCell;
using autonav::PlanStatus;
using autonav_nav2_plugins::cellToWorld;
using autonav_nav2_plugins::GridGeometry;

namespace
{

/// The exact copy the plugin's extractCostGrid() performs.
CostGrid toCostGrid(const nav2_costmap_2d::Costmap2D & costmap)
{
  CostGrid grid;
  grid.width = static_cast<int>(costmap.getSizeInCellsX());
  grid.height = static_cast<int>(costmap.getSizeInCellsY());
  const auto * chars = costmap.getCharMap();
  grid.costs.assign(
    chars, chars + static_cast<std::size_t>(grid.width) * static_cast<std::size_t>(grid.height));
  return grid;
}

GridGeometry geometryOf(const nav2_costmap_2d::Costmap2D & costmap)
{
  return {costmap.getResolution(), costmap.getOriginX(), costmap.getOriginY()};
}

}  // namespace

TEST(CostmapAgreement, CostValueConstantsMatchNav2)
{
  // autonav_core hard-codes these so it can stay ROS-free; if Nav2 ever changed them the
  // planner would treat lethal cells as merely expensive.
  EXPECT_EQ(autonav::cost::kLethal, nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(autonav::cost::kInscribed, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(autonav::cost::kUnknown, nav2_costmap_2d::NO_INFORMATION);
  EXPECT_EQ(autonav::cost::kFree, nav2_costmap_2d::FREE_SPACE);
}

TEST(CostmapAgreement, CellIndexingMatchesCellForCell)
{
  nav2_costmap_2d::Costmap2D costmap(8, 5, 0.1, -0.4, 1.0, nav2_costmap_2d::FREE_SPACE);
  // A distinctive pattern so a transposed or row-flipped copy cannot pass.
  costmap.setCost(0, 0, 10);
  costmap.setCost(7, 0, 20);
  costmap.setCost(0, 4, 30);
  costmap.setCost(7, 4, 40);
  costmap.setCost(3, 2, nav2_costmap_2d::LETHAL_OBSTACLE);

  const auto grid = toCostGrid(costmap);
  ASSERT_EQ(grid.width, 8);
  ASSERT_EQ(grid.height, 5);
  for (int y = 0; y < grid.height; ++y) {
    for (int x = 0; x < grid.width; ++x) {
      ASSERT_EQ(grid.at(x, y), costmap.getCost(x, y)) << "cell (" << x << ", " << y << ")";
    }
  }
  EXPECT_EQ(grid.at(0, 0), 10);
  EXPECT_EQ(grid.at(7, 4), 40);
}

TEST(CostmapAgreement, CellToWorldMatchesCostmapMapToWorld)
{
  nav2_costmap_2d::Costmap2D costmap(20, 12, 0.05, -0.5, 2.25, nav2_costmap_2d::FREE_SPACE);
  const auto geometry = geometryOf(costmap);

  for (unsigned int my = 0; my < costmap.getSizeInCellsY(); ++my) {
    for (unsigned int mx = 0; mx < costmap.getSizeInCellsX(); ++mx) {
      double wx = 0.0;
      double wy = 0.0;
      costmap.mapToWorld(mx, my, wx, wy);
      const auto ours = cellToWorld(
        geometry, {static_cast<double>(mx), static_cast<double>(my)});
      ASSERT_NEAR(ours.x, wx, 1e-12) << "cell (" << mx << ", " << my << ")";
      ASSERT_NEAR(ours.y, wy, 1e-12) << "cell (" << mx << ", " << my << ")";
    }
  }
}

TEST(AStarOnCostmap, RoutesAroundALethalWallThroughItsGap)
{
  // 40x20 cells at 0.1 m. A vertical wall at x = 20 with a gap at y = 15..19.
  nav2_costmap_2d::Costmap2D costmap(40, 20, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int y = 0; y < 15; ++y) {
    costmap.setCost(20, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }

  const auto grid = toCostGrid(costmap);
  AStarConfig config;
  config.cost_weight = 0.0;  // shortest path, so the detour is unambiguous
  const AStarPlanner planner(config);
  const auto result = planner.plan(grid, GridCell{2, 2}, GridCell{37, 2});

  ASSERT_EQ(result.status, PlanStatus::kSuccess) << autonav::toString(result.status);
  ASSERT_FALSE(result.path.empty());
  EXPECT_EQ(result.path.front(), (GridCell{2, 2}));
  EXPECT_EQ(result.path.back(), (GridCell{37, 2}));

  // No step may land on a lethal cell, and the path must pass through the gap.
  bool used_gap = false;
  for (const auto & cell : result.path) {
    ASSERT_NE(costmap.getCost(cell.x, cell.y), nav2_costmap_2d::LETHAL_OBSTACLE)
      << "path crosses the wall at (" << cell.x << ", " << cell.y << ")";
    if (cell.x == 20 && cell.y >= 15) {
      used_gap = true;
    }
  }
  EXPECT_TRUE(used_gap) << "path did not go through the only opening";
}

TEST(AStarOnCostmap, ReportsNoPathWhenTheWallIsSealed)
{
  nav2_costmap_2d::Costmap2D costmap(40, 20, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int y = 0; y < 20; ++y) {
    costmap.setCost(20, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  const auto grid = toCostGrid(costmap);
  const auto result = AStarPlanner().plan(grid, GridCell{2, 2}, GridCell{37, 2});
  EXPECT_EQ(result.status, PlanStatus::kNoPath) << autonav::toString(result.status);
}

TEST(AStarOnCostmap, InflationCostPushesThePathAwayFromTheWall)
{
  // A lethal wall with a graded inflation skirt, like nav2's inflation layer produces.
  nav2_costmap_2d::Costmap2D costmap(40, 30, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int y = 0; y < 30; ++y) {
    costmap.setCost(0, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    for (unsigned int x = 1; x <= 8; ++x) {
      costmap.setCost(x, y, static_cast<unsigned char>(200 / x));
    }
  }
  const auto grid = toCostGrid(costmap);

  const auto run = [&grid](double weight) {
      AStarConfig config;
      config.cost_weight = weight;
      const auto result = AStarPlanner(config).plan(grid, GridCell{2, 2}, GridCell{2, 27});
      double mean_x = 0.0;
      for (const auto & c : result.path) {
        mean_x += c.x;
      }
      return std::make_pair(result.status, mean_x / static_cast<double>(result.path.size()));
    };

  const auto shortest = run(0.0);
  const auto cautious = run(5.0);
  ASSERT_EQ(shortest.first, PlanStatus::kSuccess);
  ASSERT_EQ(cautious.first, PlanStatus::kSuccess);
  // Weighting the cell cost should buy clearance: the cautious path sits further out.
  EXPECT_GT(cautious.second, shortest.second + 1.0)
    << "shortest mean x = " << shortest.second << ", cautious = " << cautious.second;
}

TEST(AStarOnCostmap, UnknownSpaceIsBlockedUnlessAllowed)
{
  nav2_costmap_2d::Costmap2D costmap(20, 10, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int y = 0; y < 10; ++y) {
    costmap.setCost(10, y, nav2_costmap_2d::NO_INFORMATION);
  }
  const auto grid = toCostGrid(costmap);

  AStarConfig blocked;
  blocked.allow_unknown = false;
  EXPECT_EQ(
    AStarPlanner(blocked).plan(grid, GridCell{2, 5}, GridCell{17, 5}).status,
    PlanStatus::kNoPath);

  AStarConfig permitted;
  permitted.allow_unknown = true;
  EXPECT_EQ(
    AStarPlanner(permitted).plan(grid, GridCell{2, 5}, GridCell{17, 5}).status,
    PlanStatus::kSuccess);
}

TEST(AStarOnCostmap, SmoothedPathStaysOffObstaclesAndKeepsItsEndpoints)
{
  nav2_costmap_2d::Costmap2D costmap(40, 20, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int y = 0; y < 15; ++y) {
    costmap.setCost(20, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  const auto grid = toCostGrid(costmap);
  const auto result = AStarPlanner().plan(grid, GridCell{2, 2}, GridCell{37, 2});
  ASSERT_EQ(result.status, PlanStatus::kSuccess);

  const auto smoothed = autonav::smoothPath(
    result.path, grid, autonav::cost::kInscribed);
  ASSERT_EQ(smoothed.size(), result.path.size());
  // End points are pinned, or the robot would be told to start somewhere it is not.
  EXPECT_NEAR(smoothed.front().x, 2.0, 1e-9);
  EXPECT_NEAR(smoothed.front().y, 2.0, 1e-9);
  EXPECT_NEAR(smoothed.back().x, 37.0, 1e-9);
  EXPECT_NEAR(smoothed.back().y, 2.0, 1e-9);

  for (const auto & p : smoothed) {
    const int x = static_cast<int>(std::lround(p.x));
    const int y = static_cast<int>(std::lround(p.y));
    ASSERT_TRUE(grid.inBounds(x, y));
    ASSERT_LT(grid.at(x, y), autonav::cost::kInscribed)
      << "smoothed point (" << p.x << ", " << p.y << ") sits on an obstacle";
  }
}
