#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

#include "autonav_core/occupancy_grid.hpp"

using autonav::OccupancyGrid;
using autonav::kPi;

TEST(OccupancyGrid, WorldToMapAndBack)
{
  OccupancyGrid map(100, 50, 0.1, -5.0, -2.5);
  int mx = 0;
  int my = 0;
  ASSERT_TRUE(map.worldToMap(0.03, 0.07, mx, my));
  EXPECT_EQ(mx, 50);
  EXPECT_EQ(my, 25);
  const auto c = map.mapToWorld(mx, my);
  EXPECT_NEAR(c.x, 0.05, 1e-12);  // cell centre
  EXPECT_NEAR(c.y, 0.05, 1e-12);
}

TEST(OccupancyGrid, WorldToMapRejectsPointsOutside)
{
  OccupancyGrid map(10, 10, 0.1, 0.0, 0.0);
  int mx = 0;
  int my = 0;
  EXPECT_FALSE(map.worldToMap(-0.01, 0.5, mx, my));
  EXPECT_FALSE(map.worldToMap(0.5, 1.0, mx, my));  // upper edge is exclusive
  EXPECT_TRUE(map.worldToMap(0.999, 0.999, mx, my));
}

TEST(OccupancyGrid, FillRectUsesCellCentres)
{
  OccupancyGrid map(20, 20, 0.1, 0.0, 0.0);
  map.fillRect(0.5, 0.5, 0.8, 0.6, OccupancyGrid::kOccupied);
  // Cells whose centres lie in [0.5, 0.8] x [0.5, 0.6]: x = 5,6,7 ; y = 5.
  int count = 0;
  for (int y = 0; y < 20; ++y) {
    for (int x = 0; x < 20; ++x) {
      count += map.isOccupied(x, y) ? 1 : 0;
    }
  }
  EXPECT_EQ(count, 3);
  EXPECT_TRUE(map.isOccupied(5, 5));
  EXPECT_TRUE(map.isOccupied(7, 5));
}

TEST(OccupancyGrid, RaycastHitsWallAtExactDistance)
{
  OccupancyGrid map(200, 200, 0.05, 0.0, 0.0);
  map.fillRect(5.0, 0.0, 5.1, 10.0, OccupancyGrid::kOccupied);  // wall starting at x = 5.0
  EXPECT_NEAR(map.raycast({1.0, 5.0, 0.0}, 20.0), 4.0, 1e-9);
  // 45 degrees: the ray hits the wall plane x = 5 after 4 * sqrt(2).
  EXPECT_NEAR(map.raycast({1.0, 1.0, kPi / 4}, 20.0), 4.0 * std::sqrt(2.0), 0.05);
}

TEST(OccupancyGrid, RaycastReturnsMaxRangeWithoutHit)
{
  OccupancyGrid map(200, 200, 0.05, 0.0, 0.0);
  map.fillRect(5.0, 0.0, 5.1, 10.0, OccupancyGrid::kOccupied);
  EXPECT_DOUBLE_EQ(map.raycast({1.0, 5.0, 0.0}, 3.0), 3.0);    // wall beyond max range
  EXPECT_DOUBLE_EQ(map.raycast({1.0, 5.0, kPi}, 20.0), 20.0);  // leaves the map
}

TEST(OccupancyGrid, UnknownCellsAreNeitherFreeNorOccupied)
{
  OccupancyGrid map(5, 5, 0.1, 0.0, 0.0, OccupancyGrid::kUnknown);
  EXPECT_FALSE(map.isFree(2, 2));
  EXPECT_FALSE(map.isOccupied(2, 2));
}

TEST(DistanceField, SingleObstacleGivesEuclideanDistances)
{
  OccupancyGrid map(21, 21, 0.1, 0.0, 0.0);
  map.set(10, 10, OccupancyGrid::kOccupied);
  const auto df = autonav::computeDistanceField(map);
  EXPECT_FLOAT_EQ(df[map.index(10, 10)], 0.0f);
  EXPECT_NEAR(df[map.index(13, 14)], 0.5, 1e-6);  // 3-4-5 triangle, 0.1 m cells
  EXPECT_NEAR(df[map.index(0, 0)], std::hypot(10.0, 10.0) * 0.1, 1e-5);
}

TEST(DistanceField, MatchesBruteForceOnRandomMap)
{
  OccupancyGrid map(37, 23, 0.05, 0.0, 0.0);
  std::mt19937 rng(3);
  std::bernoulli_distribution occupied(0.05);
  for (int y = 0; y < map.height(); ++y) {
    for (int x = 0; x < map.width(); ++x) {
      if (occupied(rng)) {
        map.set(x, y, OccupancyGrid::kOccupied);
      }
    }
  }
  const auto df = autonav::computeDistanceField(map);
  for (int y = 0; y < map.height(); ++y) {
    for (int x = 0; x < map.width(); ++x) {
      double best = std::numeric_limits<double>::infinity();
      for (int oy = 0; oy < map.height(); ++oy) {
        for (int ox = 0; ox < map.width(); ++ox) {
          if (map.isOccupied(ox, oy)) {
            best = std::min(best, std::hypot(double(ox - x), double(oy - y)) * 0.05);
          }
        }
      }
      ASSERT_NEAR(df[map.index(x, y)], best, 1e-5) << "cell " << x << "," << y;
    }
  }
}

TEST(DistanceField, EmptyMapIsInfinite)
{
  OccupancyGrid map(8, 8, 0.1, 0.0, 0.0);
  const auto df = autonav::computeDistanceField(map);
  for (float d : df) {
    EXPECT_TRUE(std::isinf(d));
  }
}
