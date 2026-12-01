#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <queue>
#include <random>

#include "autonav_core/astar_planner.hpp"

using autonav::AStarConfig;
using autonav::AStarPlanner;
using autonav::CostGrid;
using autonav::GridCell;
using autonav::PlanStatus;
namespace cost = autonav::cost;

namespace
{

CostGrid makeGrid(int w, int h, std::uint8_t fill = cost::kFree)
{
  return {w, h, std::vector<std::uint8_t>(static_cast<std::size_t>(w * h), fill)};
}

void setCost(CostGrid & g, int x, int y, std::uint8_t c)
{
  g.costs[static_cast<std::size_t>(y * g.width + x)] = c;
}

/// Every step moves to an 8-neighbour and every cell is traversable.
void expectValidPath(const CostGrid & g, const std::vector<GridCell> & path)
{
  ASSERT_FALSE(path.empty());
  for (std::size_t i = 0; i < path.size(); ++i) {
    EXPECT_LT(g.at(path[i].x, path[i].y), cost::kInscribed);
    if (i > 0) {
      EXPECT_LE(std::abs(path[i].x - path[i - 1].x), 1);
      EXPECT_LE(std::abs(path[i].y - path[i - 1].y), 1);
    }
  }
}

/// Reference Dijkstra with the same step-cost rules, used to prove A* returns optimal costs.
double dijkstraCost(const CostGrid & g, GridCell s, GridCell t, const AStarConfig & cfg)
{
  const double r2 = std::sqrt(2.0);
  const int w = g.width;
  std::vector<double> dist(g.costs.size(), std::numeric_limits<double>::infinity());
  using Item = std::pair<double, int>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> pq;
  const auto free = [&](int x, int y) {
      return g.inBounds(x, y) && g.at(x, y) < cfg.obstacle_cost;
    };
  dist[s.y * w + s.x] = 0.0;
  pq.push({0.0, s.y * w + s.x});
  while (!pq.empty()) {
    auto [d, i] = pq.top();
    pq.pop();
    if (d > dist[i]) {
      continue;
    }
    const int x = i % w;
    const int y = i / w;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if ((dx == 0 && dy == 0) || !free(x + dx, y + dy)) {
          continue;
        }
        if (dx != 0 && dy != 0 && (!free(x + dx, y) || !free(x, y + dy))) {
          continue;
        }
        const double len = (dx != 0 && dy != 0) ? r2 : 1.0;
        const double step = len * (1.0 + cfg.cost_weight * g.at(x + dx, y + dy) / 252.0);
        const int j = (y + dy) * w + (x + dx);
        if (d + step < dist[j]) {
          dist[j] = d + step;
          pq.push({dist[j], j});
        }
      }
    }
  }
  return dist[t.y * w + t.x];
}

}  // namespace

TEST(AStar, StraightLineOnEmptyGrid)
{
  const auto grid = makeGrid(20, 5);
  const auto r = AStarPlanner().plan(grid, {0, 2}, {10, 2});
  ASSERT_EQ(r.status, PlanStatus::kSuccess);
  EXPECT_EQ(r.path.size(), 11u);
  EXPECT_NEAR(r.cost, 10.0, 1e-9);
  EXPECT_EQ(r.path.front(), (GridCell{0, 2}));
  EXPECT_EQ(r.path.back(), (GridCell{10, 2}));
}

TEST(AStar, DiagonalPathCostIsOctileDistance)
{
  const auto grid = makeGrid(10, 10);
  const auto r = AStarPlanner().plan(grid, {0, 0}, {5, 3});
  ASSERT_EQ(r.status, PlanStatus::kSuccess);
  EXPECT_NEAR(r.cost, 2.0 + 3.0 * std::sqrt(2.0), 1e-9);
}

TEST(AStar, StartEqualsGoal)
{
  const auto r = AStarPlanner().plan(makeGrid(5, 5), {2, 2}, {2, 2});
  ASSERT_EQ(r.status, PlanStatus::kSuccess);
  EXPECT_EQ(r.path.size(), 1u);
}

TEST(AStar, GoesAroundWallThroughGap)
{
  auto grid = makeGrid(20, 20);
  for (int y = 0; y < 18; ++y) {
    setCost(grid, 10, y, cost::kLethal);  // wall with a gap at y = 18, 19
  }
  const auto r = AStarPlanner().plan(grid, {2, 2}, {17, 2});
  ASSERT_EQ(r.status, PlanStatus::kSuccess);
  expectValidPath(grid, r.path);
  bool passed_gap = false;
  for (const auto & c : r.path) {
    passed_gap |= (c.x == 10 && c.y >= 18);
  }
  EXPECT_TRUE(passed_gap);
}

TEST(AStar, ReportsFailureModes)
{
  auto grid = makeGrid(10, 10);
  setCost(grid, 1, 1, cost::kLethal);
  setCost(grid, 8, 8, cost::kInscribed);
  AStarPlanner planner;
  EXPECT_EQ(planner.plan(grid, {-1, 0}, {5, 5}).status, PlanStatus::kStartOutOfBounds);
  EXPECT_EQ(planner.plan(grid, {0, 0}, {10, 5}).status, PlanStatus::kGoalOutOfBounds);
  EXPECT_EQ(planner.plan(grid, {1, 1}, {5, 5}).status, PlanStatus::kStartBlocked);
  EXPECT_EQ(planner.plan(grid, {0, 0}, {8, 8}).status, PlanStatus::kGoalBlocked);

  // Enclose the goal completely.
  for (int x = 4; x <= 6; ++x) {
    for (int y = 4; y <= 6; ++y) {
      if (x != 5 || y != 5) {
        setCost(grid, x, y, cost::kLethal);
      }
    }
  }
  EXPECT_EQ(planner.plan(grid, {0, 0}, {5, 5}).status, PlanStatus::kNoPath);
}

TEST(AStar, DoesNotCutCorners)
{
  auto grid = makeGrid(3, 3);
  setCost(grid, 1, 0, cost::kLethal);
  setCost(grid, 0, 1, cost::kLethal);
  // (0,0) -> (1,1) is only reachable by squeezing diagonally between two obstacles.
  EXPECT_EQ(AStarPlanner().plan(grid, {0, 0}, {1, 1}).status, PlanStatus::kNoPath);
}

TEST(AStar, UnknownSpaceIsConfigurable)
{
  auto grid = makeGrid(10, 3);
  for (int y = 0; y < 3; ++y) {
    setCost(grid, 5, y, cost::kUnknown);
  }
  EXPECT_EQ(AStarPlanner().plan(grid, {0, 1}, {9, 1}).status, PlanStatus::kNoPath);
  AStarConfig cfg;
  cfg.allow_unknown = true;
  EXPECT_EQ(AStarPlanner(cfg).plan(grid, {0, 1}, {9, 1}).status, PlanStatus::kSuccess);
}

TEST(AStar, CostWeightTradesLengthForClearance)
{
  // A short route through a high-cost band (e.g. close to obstacles) and a long free detour.
  auto grid = makeGrid(30, 12);
  for (int x = 0; x < 30; ++x) {
    for (int y = 0; y < 10; ++y) {
      setCost(grid, x, y, 200);
    }
  }
  const GridCell start{0, 0};
  const GridCell goal{29, 0};

  AStarConfig shortest;
  shortest.cost_weight = 0.0;
  const auto direct = AStarPlanner(shortest).plan(grid, start, goal);
  ASSERT_EQ(direct.status, PlanStatus::kSuccess);
  int direct_max_y = 0;
  for (const auto & c : direct.path) {
    direct_max_y = std::max(direct_max_y, c.y);
  }
  EXPECT_EQ(direct_max_y, 0);  // ignores cost, drives straight through

  AStarConfig careful;
  careful.cost_weight = 3.0;
  const auto detour = AStarPlanner(careful).plan(grid, start, goal);
  ASSERT_EQ(detour.status, PlanStatus::kSuccess);
  int detour_max_y = 0;
  for (const auto & c : detour.path) {
    detour_max_y = std::max(detour_max_y, c.y);
  }
  EXPECT_GE(detour_max_y, 10);  // goes around through the free band
}

TEST(AStar, MatchesDijkstraOnRandomCostmaps)
{
  std::mt19937 rng(17);
  std::uniform_int_distribution<int> cell_cost(0, 252);
  std::bernoulli_distribution lethal(0.2);
  AStarConfig cfg;
  cfg.cost_weight = 2.0;
  const AStarPlanner planner(cfg);
  for (int trial = 0; trial < 20; ++trial) {
    auto grid = makeGrid(40, 30);
    for (auto & c : grid.costs) {
      c = lethal(rng) ? cost::kLethal : static_cast<std::uint8_t>(cell_cost(rng));
    }
    const GridCell s{0, 0};
    const GridCell t{39, 29};
    setCost(grid, s.x, s.y, 0);
    setCost(grid, t.x, t.y, 0);
    const double reference = dijkstraCost(grid, s, t, cfg);
    const auto r = planner.plan(grid, s, t);
    if (std::isinf(reference)) {
      EXPECT_EQ(r.status, PlanStatus::kNoPath);
    } else {
      ASSERT_EQ(r.status, PlanStatus::kSuccess);
      EXPECT_NEAR(r.cost, reference, 1e-6) << "trial " << trial;
      expectValidPath(grid, r.path);
    }
  }
}

TEST(AStar, ExpansionLimitStopsSearch)
{
  AStarConfig cfg;
  cfg.max_expansions = 10;
  const auto r = AStarPlanner(cfg).plan(makeGrid(100, 100), {0, 0}, {99, 99});
  EXPECT_EQ(r.status, PlanStatus::kExpansionLimit);
}

TEST(Smoother, KeepsEndpointsAndStaysCollisionFree)
{
  auto grid = makeGrid(40, 40);
  for (int y = 0; y < 30; ++y) {
    setCost(grid, 20, y, cost::kLethal);
  }
  const auto r = AStarPlanner().plan(grid, {5, 5}, {35, 5});
  ASSERT_EQ(r.status, PlanStatus::kSuccess);
  const auto smooth = autonav::smoothPath(r.path, grid, cost::kInscribed);
  ASSERT_EQ(smooth.size(), r.path.size());
  EXPECT_DOUBLE_EQ(smooth.front().x, 5.0);
  EXPECT_DOUBLE_EQ(smooth.back().x, 35.0);
  for (const auto & p : smooth) {
    EXPECT_LT(grid.at(int(std::lround(p.x)), int(std::lround(p.y))), cost::kInscribed);
  }

  // Smoothing should reduce the total absolute heading change ("wiggliness").
  const auto total_turning = [](const auto & pts) {
      double sum = 0.0;
      for (std::size_t i = 2; i < pts.size(); ++i) {
        const double a0 = std::atan2(pts[i - 1].y - pts[i - 2].y, pts[i - 1].x - pts[i - 2].x);
        const double a1 = std::atan2(pts[i].y - pts[i - 1].y, pts[i].x - pts[i - 1].x);
        sum += std::abs(autonav::angleDiff(a1, a0));
      }
      return sum;
    };
  std::vector<autonav::Point2D> raw;
  for (const auto & c : r.path) {
    raw.push_back({double(c.x), double(c.y)});
  }
  EXPECT_LT(total_turning(smooth), total_turning(raw));
}
