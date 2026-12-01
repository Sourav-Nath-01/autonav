#include "autonav_core/occupancy_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace autonav
{

OccupancyGrid::OccupancyGrid(
  int width, int height, double resolution, double origin_x, double origin_y, std::int8_t fill)
: width_(width), height_(height), resolution_(resolution), origin_x_(origin_x), origin_y_(origin_y)
{
  if (width <= 0 || height <= 0 || resolution <= 0.0) {
    throw std::invalid_argument("OccupancyGrid: width, height and resolution must be positive");
  }
  data_.assign(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), fill);
}

bool OccupancyGrid::worldToMap(double wx, double wy, int & mx, int & my) const
{
  const double gx = (wx - origin_x_) / resolution_;
  const double gy = (wy - origin_y_) / resolution_;
  if (gx < 0.0 || gy < 0.0 || gx >= width_ || gy >= height_) {
    return false;
  }
  mx = static_cast<int>(gx);
  my = static_cast<int>(gy);
  return true;
}

Point2D OccupancyGrid::mapToWorld(int mx, int my) const
{
  return {origin_x_ + (mx + 0.5) * resolution_, origin_y_ + (my + 0.5) * resolution_};
}

void OccupancyGrid::setThresholds(std::int8_t occupied_threshold, std::int8_t free_threshold)
{
  occupied_threshold_ = occupied_threshold;
  free_threshold_ = free_threshold;
}

void OccupancyGrid::fillRect(
  double x_min, double y_min, double x_max, double y_max, std::int8_t value)
{
  // Fill every cell whose centre lies inside the rectangle.
  const int mx0 = std::max(0, static_cast<int>(std::ceil((x_min - origin_x_) / resolution_ - 0.5)));
  const int my0 = std::max(0, static_cast<int>(std::ceil((y_min - origin_y_) / resolution_ - 0.5)));
  const int mx1 =
    std::min(width_ - 1, static_cast<int>(std::floor((x_max - origin_x_) / resolution_ - 0.5)));
  const int my1 =
    std::min(height_ - 1, static_cast<int>(std::floor((y_max - origin_y_) / resolution_ - 0.5)));
  for (int my = my0; my <= my1; ++my) {
    for (int mx = mx0; mx <= mx1; ++mx) {
      set(mx, my, value);
    }
  }
}

double OccupancyGrid::raycast(const Pose2D & origin, double max_range) const
{
  // Work in continuous grid units (1 unit = 1 cell).
  const double gx = (origin.x - origin_x_) / resolution_;
  const double gy = (origin.y - origin_y_) / resolution_;
  int cx = static_cast<int>(std::floor(gx));
  int cy = static_cast<int>(std::floor(gy));
  if (!inBounds(cx, cy)) {
    return max_range;
  }
  if (isOccupied(cx, cy)) {
    return 0.0;
  }

  constexpr double kInf = std::numeric_limits<double>::infinity();
  const double dx = std::cos(origin.theta);
  const double dy = std::sin(origin.theta);
  const int step_x = dx > 0.0 ? 1 : -1;
  const int step_y = dy > 0.0 ? 1 : -1;
  // Ray parameter t (in cells) needed to cross one full cell along each axis.
  const double t_delta_x = dx != 0.0 ? std::abs(1.0 / dx) : kInf;
  const double t_delta_y = dy != 0.0 ? std::abs(1.0 / dy) : kInf;
  // Ray parameter at which we cross the first vertical / horizontal cell boundary.
  double t_max_x = dx > 0.0 ? (cx + 1.0 - gx) / dx : (dx < 0.0 ? (gx - cx) / -dx : kInf);
  double t_max_y = dy > 0.0 ? (cy + 1.0 - gy) / dy : (dy < 0.0 ? (gy - cy) / -dy : kInf);

  const double t_limit = max_range / resolution_;
  while (true) {
    double t = 0.0;
    if (t_max_x < t_max_y) {
      t = t_max_x;
      t_max_x += t_delta_x;
      cx += step_x;
    } else {
      t = t_max_y;
      t_max_y += t_delta_y;
      cy += step_y;
    }
    if (t > t_limit || !inBounds(cx, cy)) {
      return max_range;
    }
    if (isOccupied(cx, cy)) {
      return t * resolution_;
    }
  }
}

namespace
{

/// 1D squared-distance transform of a sampled function f (lower envelope of parabolas).
/// v: indices of parabolas in the envelope, z: boundaries between them.
void distanceTransform1D(
  const std::vector<double> & f, std::vector<double> & d, std::vector<int> & v,
  std::vector<double> & z, int n)
{
  constexpr double kInf = std::numeric_limits<double>::infinity();
  // Horizontal position where the parabola rooted at q intersects the one rooted at p.
  const auto intersection = [&f](int q, int p) {
      return ((f[q] + double(q) * q) - (f[p] + double(p) * p)) / (2.0 * q - 2.0 * p);
    };

  int k = 0;  // index of the right-most parabola in the lower envelope
  v[0] = 0;
  z[0] = -kInf;
  z[1] = kInf;
  for (int q = 1; q < n; ++q) {
    double s = intersection(q, v[k]);
    while (s <= z[k]) {  // new parabola hides the previous one completely
      --k;
      s = intersection(q, v[k]);
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = kInf;
  }

  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) {
      ++k;
    }
    const int p = v[k];
    d[q] = double(q - p) * (q - p) + f[p];
  }
}

}  // namespace

std::vector<float> computeDistanceField(const OccupancyGrid & grid)
{
  // A large finite value instead of +inf keeps the parabola intersections well defined.
  constexpr double kFar = 1e20;
  const int w = grid.width();
  const int h = grid.height();
  const int n_max = std::max(w, h);

  std::vector<double> sq(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      sq[grid.index(x, y)] = grid.isOccupied(x, y) ? 0.0 : kFar;
    }
  }

  // The 2D squared EDT is separable: a 1D transform over columns, then over rows.
  std::vector<double> f(n_max);
  std::vector<double> d(n_max);
  std::vector<int> v(n_max);
  std::vector<double> z(n_max + 1);

  for (int x = 0; x < w; ++x) {
    for (int y = 0; y < h; ++y) {
      f[y] = sq[grid.index(x, y)];
    }
    distanceTransform1D(f, d, v, z, h);
    for (int y = 0; y < h; ++y) {
      sq[grid.index(x, y)] = d[y];
    }
  }
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      f[x] = sq[grid.index(x, y)];
    }
    distanceTransform1D(f, d, v, z, w);
    for (int x = 0; x < w; ++x) {
      sq[grid.index(x, y)] = d[x];
    }
  }

  std::vector<float> out(sq.size());
  const double res = grid.resolution();
  for (std::size_t i = 0; i < sq.size(); ++i) {
    out[i] = sq[i] >= kFar * 0.5 ? std::numeric_limits<float>::infinity() :
      static_cast<float>(std::sqrt(sq[i]) * res);
  }
  return out;
}

}  // namespace autonav
