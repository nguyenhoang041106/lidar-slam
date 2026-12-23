// Points and poses in the plane.
#pragma once

#include <cmath>
#include <vector>

namespace slam {

inline constexpr double kPi = 3.14159265358979323846;

// Wraps an angle into (-pi, pi].
inline double wrapAngle(double a) {
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a <= 0.0) a += 2.0 * kPi;
  return a - kPi;
}

struct Vec2 {
  double x = 0.0;
  double y = 0.0;

  Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
  Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
  Vec2 operator*(double s) const { return {x * s, y * s}; }
  double dot(const Vec2& o) const { return x * o.x + y * o.y; }
  double cross(const Vec2& o) const { return x * o.y - y * o.x; }
  double norm() const { return std::hypot(x, y); }
};

// A rigid transform in the plane: rotate by theta, then translate by (x, y).
// A robot pose is the transform that takes robot coordinates to map coordinates.
struct Pose2 {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;

  Vec2 translation() const { return {x, y}; }

  Vec2 operator*(const Vec2& p) const {
    const double c = std::cos(theta), s = std::sin(theta);
    return {x + c * p.x - s * p.y, y + s * p.x + c * p.y};
  }

  Pose2 operator*(const Pose2& o) const {
    const Vec2 t = *this * o.translation();
    return {t.x, t.y, wrapAngle(theta + o.theta)};
  }

  Pose2 inverse() const {
    const double c = std::cos(theta), s = std::sin(theta);
    return {-(c * x + s * y), -(-s * x + c * y), wrapAngle(-theta)};
  }

  // The motion that leads from this pose to `o`, seen from this pose.
  Pose2 between(const Pose2& o) const { return inverse() * o; }
};

using PointCloud = std::vector<Vec2>;

}  // namespace slam
