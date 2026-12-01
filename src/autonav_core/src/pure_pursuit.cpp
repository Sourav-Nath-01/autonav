#include "autonav_core/pure_pursuit.hpp"

#include <algorithm>
#include <cmath>

namespace autonav
{

PurePursuit::PurePursuit(const PurePursuitConfig & config)
: config_(config) {}

double PurePursuit::lookaheadDistance(double speed) const
{
  return std::clamp(
    std::abs(speed) * config_.lookahead_time, config_.min_lookahead_dist,
    config_.max_lookahead_dist);
}

Point2D PurePursuit::findLookaheadPoint(const std::vector<Point2D> & path, double lookahead)
{
  if (path.empty()) {
    return {};
  }
  for (std::size_t i = 0; i < path.size(); ++i) {
    if (std::hypot(path[i].x, path[i].y) < lookahead) {
      continue;
    }
    if (i == 0) {
      return path[0];
    }
    // Segment a -> b with `a` inside the lookahead circle and `b` on/outside it.
    // Solve |a + t (b - a)|^2 = L^2 for t in [0, 1]; the larger root is the exit point.
    const Point2D & a = path[i - 1];
    const Point2D & b = path[i];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double qa = dx * dx + dy * dy;
    if (qa < 1e-12) {
      return b;
    }
    const double qb = 2.0 * (a.x * dx + a.y * dy);
    const double qc = a.x * a.x + a.y * a.y - lookahead * lookahead;
    const double disc = std::max(0.0, qb * qb - 4.0 * qa * qc);
    const double t = std::clamp((-qb + std::sqrt(disc)) / (2.0 * qa), 0.0, 1.0);
    return {a.x + t * dx, a.y + t * dy};
  }
  return path.back();
}

double PurePursuit::remainingLength(const std::vector<Point2D> & path)
{
  if (path.empty()) {
    return 0.0;
  }
  double length = std::hypot(path.front().x, path.front().y);
  for (std::size_t i = 1; i < path.size(); ++i) {
    length += distance(path[i - 1], path[i]);
  }
  return length;
}

PurePursuitOutput PurePursuit::computeCommand(
  const std::vector<Point2D> & path, double current_speed) const
{
  PurePursuitOutput out;
  if (path.empty()) {
    return out;
  }

  const double lookahead = lookaheadDistance(current_speed);
  const Point2D target = findLookaheadPoint(path, lookahead);
  out.lookahead_point = target;
  const double dist_sq = target.x * target.x + target.y * target.y;
  const double heading_error = std::atan2(target.y, target.x);

  // Path is behind or far to the side: turn on the spot first (a diff-drive robot can).
  if (dist_sq > 1e-6 && std::abs(heading_error) > config_.rotate_to_heading_angle) {
    out.rotating_in_place = true;
    out.cmd.angular = std::copysign(config_.rotate_to_heading_angular_vel, heading_error);
    return out;
  }

  // Pure pursuit geometry: the arc through the origin (tangent to the heading) and the
  // lookahead point (x, y) has curvature k = 2 y / (x^2 + y^2).
  out.curvature = dist_sq > 1e-9 ? 2.0 * target.y / dist_sq : 0.0;
  const double abs_curvature = std::abs(out.curvature);

  double v = config_.desired_linear_vel;
  if (abs_curvature > 1e-6) {
    const double radius = 1.0 / abs_curvature;
    if (radius < config_.curvature_slowdown_radius) {
      v *= radius / config_.curvature_slowdown_radius;
    }
  }
  const double remaining = remainingLength(path);
  if (remaining < config_.approach_slowdown_dist) {
    v = std::min(v, config_.desired_linear_vel * remaining / config_.approach_slowdown_dist);
  }
  v = std::max(v, config_.min_linear_vel);

  double w = v * out.curvature;
  if (std::abs(w) > config_.max_angular_vel) {
    // Saturate w but keep the same arc by lowering v accordingly.
    w = std::copysign(config_.max_angular_vel, w);
    v = config_.max_angular_vel / abs_curvature;
  }
  out.cmd = {v, w};
  return out;
}

}  // namespace autonav
