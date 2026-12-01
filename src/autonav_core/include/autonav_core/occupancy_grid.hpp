// 2D occupancy grid (same value convention as nav_msgs/OccupancyGrid) plus the
// geometric queries the localizer needs: ray casting and a Euclidean distance field.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "autonav_core/geometry.hpp"

namespace autonav
{

struct GridCell
{
  int x{0};
  int y{0};
  bool operator==(const GridCell & other) const {return x == other.x && y == other.y;}
  bool operator!=(const GridCell & other) const {return !(*this == other);}
};

/// Row-major occupancy grid. Values: -1 = unknown, 0..100 = occupancy probability (%).
/// The map origin is the world position of the outer corner of cell (0, 0); map yaw is 0.
class OccupancyGrid
{
public:
  static constexpr std::int8_t kUnknown = -1;
  static constexpr std::int8_t kFree = 0;
  static constexpr std::int8_t kOccupied = 100;

  OccupancyGrid() = default;
  OccupancyGrid(
    int width, int height, double resolution, double origin_x, double origin_y,
    std::int8_t fill = kFree);

  int width() const {return width_;}
  int height() const {return height_;}
  double resolution() const {return resolution_;}
  double originX() const {return origin_x_;}
  double originY() const {return origin_y_;}

  bool inBounds(int mx, int my) const {return mx >= 0 && my >= 0 && mx < width_ && my < height_;}
  std::size_t index(int mx, int my) const
  {
    return static_cast<std::size_t>(my) * static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(mx);
  }

  std::int8_t at(int mx, int my) const {return data_[index(mx, my)];}
  void set(int mx, int my, std::int8_t value) {data_[index(mx, my)] = value;}

  /// World -> map cell. Returns false if the point lies outside the grid.
  bool worldToMap(double wx, double wy, int & mx, int & my) const;
  /// Map cell -> world coordinates of the cell centre.
  Point2D mapToWorld(int mx, int my) const;

  /// Occupied if the probability is >= occupied_threshold (default 65 %, as in map_server).
  bool isOccupied(int mx, int my) const {return at(mx, my) >= occupied_threshold_;}
  /// Free if known and the probability is <= free_threshold (default 25 %).
  bool isFree(int mx, int my) const
  {
    const auto v = at(mx, my);
    return v >= 0 && v <= free_threshold_;
  }

  void setThresholds(std::int8_t occupied_threshold, std::int8_t free_threshold);

  /// Fill an axis-aligned rectangle (world coordinates) with `value`.
  void fillRect(double x_min, double y_min, double x_max, double y_max, std::int8_t value);

  /// Exact grid traversal (Amanatides & Woo) from `origin` along `origin.theta`.
  /// Returns the distance to the first occupied cell, or max_range if none is hit.
  double raycast(const Pose2D & origin, double max_range) const;

  const std::vector<std::int8_t> & data() const {return data_;}
  std::vector<std::int8_t> & data() {return data_;}

private:
  int width_{0};
  int height_{0};
  double resolution_{0.05};
  double origin_x_{0.0};
  double origin_y_{0.0};
  std::int8_t occupied_threshold_{65};
  std::int8_t free_threshold_{25};
  std::vector<std::int8_t> data_;
};

/// Exact Euclidean distance transform (Felzenszwalb & Huttenlocher, 2012).
/// Returns, for every cell, the distance in metres to the nearest occupied cell.
/// Runs in O(width * height). If the grid has no obstacles every value is +infinity.
std::vector<float> computeDistanceField(const OccupancyGrid & grid);

}  // namespace autonav
