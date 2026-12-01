// Basic 2D geometry used by every algorithm in autonav_core.
#pragma once

#include <cmath>

namespace autonav
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

/// Wrap an angle to the interval (-pi, pi].
inline double normalizeAngle(double angle)
{
  angle = std::fmod(angle + kPi, kTwoPi);
  if (angle <= 0.0) {
    angle += kTwoPi;
  }
  return angle - kPi;
}

/// Shortest signed angular difference (a - b), wrapped to (-pi, pi].
inline double angleDiff(double a, double b)
{
  return normalizeAngle(a - b);
}

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

/// A pose in SE(2): position (x, y) in metres and heading theta in radians.
struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};

/// Pose composition a (+) b. `b` is expressed in the frame of `a`;
/// the result is expressed in the parent frame of `a`.
inline Pose2D compose(const Pose2D & a, const Pose2D & b)
{
  const double c = std::cos(a.theta);
  const double s = std::sin(a.theta);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, normalizeAngle(a.theta + b.theta)};
}

/// Inverse transform: compose(p, inverse(p)) == identity.
inline Pose2D inverse(const Pose2D & p)
{
  const double c = std::cos(p.theta);
  const double s = std::sin(p.theta);
  return {-c * p.x - s * p.y, s * p.x - c * p.y, normalizeAngle(-p.theta)};
}

/// Pose of `b` expressed in the frame of `a`, i.e. inverse(a) (+) b.
inline Pose2D between(const Pose2D & a, const Pose2D & b)
{
  return compose(inverse(a), b);
}

/// Transform a point expressed in frame `frame` into the parent frame of `frame`.
inline Point2D transformPoint(const Pose2D & frame, const Point2D & p)
{
  const double c = std::cos(frame.theta);
  const double s = std::sin(frame.theta);
  return {frame.x + c * p.x - s * p.y, frame.y + s * p.x + c * p.y};
}

inline double distance(const Point2D & a, const Point2D & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace autonav
