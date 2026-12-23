#include "core/scan_matcher.hpp"

#include <array>

namespace slam {
namespace {

struct NormalEquations {
  double cost = 0.0;
  std::array<double, 6> h{};  // upper triangle: xx xy xt yy yt tt
  std::array<double, 3> g{};
};

// Cost is the mean of (1 - occupancy)^2 over the points, plus the pull towards the
// guess.
NormalEquations build(const OccupancyGrid& grid, const PointCloud& points, const Pose2& pose,
                      const Pose2& guess, const ScanMatchOptions& options) {
  NormalEquations n;
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  for (const Vec2& p : points) {
    const double rx = c * p.x - s * p.y, ry = s * p.x + c * p.y;
    const auto m = grid.interpolate(pose.x + rx, pose.y + ry);
    const double r = 1.0 - m.value;
    const double jx = -m.dx, jy = -m.dy, jt = m.dx * ry - m.dy * rx;
    n.cost += r * r;
    n.h[0] += jx * jx;
    n.h[1] += jx * jy;
    n.h[2] += jx * jt;
    n.h[3] += jy * jy;
    n.h[4] += jy * jt;
    n.h[5] += jt * jt;
    n.g[0] += jx * r;
    n.g[1] += jy * r;
    n.g[2] += jt * r;
  }
  const double scale = points.empty() ? 0.0 : 1.0 / points.size();
  n.cost *= scale;
  for (double& v : n.h) v *= scale;
  for (double& v : n.g) v *= scale;

  const double wt = options.translationWeight * options.translationWeight;
  const double wr = options.rotationWeight * options.rotationWeight;
  const double ex = pose.x - guess.x, ey = pose.y - guess.y;
  const double et = wrapAngle(pose.theta - guess.theta);
  n.cost += wt * (ex * ex + ey * ey) + wr * et * et;
  n.h[0] += wt;
  n.h[3] += wt;
  n.h[5] += wr;
  n.g[0] += wt * ex;
  n.g[1] += wt * ey;
  n.g[2] += wr * et;
  return n;
}

// Solves the damped 3x3 system by Cramer's rule.
bool solve(const NormalEquations& n, double damping, std::array<double, 3>& step) {
  const double a = n.h[0] * (1 + damping), b = n.h[1], c = n.h[2];
  const double d = n.h[3] * (1 + damping), e = n.h[4], f = n.h[5] * (1 + damping);
  const double c00 = d * f - e * e, c01 = c * e - b * f, c02 = b * e - c * d;
  const double det = a * c00 + b * c01 + c * c02;
  if (!(std::abs(det) > 1e-18)) return false;
  const double c11 = a * f - c * c, c12 = b * c - a * e, c22 = a * d - b * b;
  step[0] = -(c00 * n.g[0] + c01 * n.g[1] + c02 * n.g[2]) / det;
  step[1] = -(c01 * n.g[0] + c11 * n.g[1] + c12 * n.g[2]) / det;
  step[2] = -(c02 * n.g[0] + c12 * n.g[1] + c22 * n.g[2]) / det;
  return true;
}

}  // namespace

ScanMatch matchScan(const OccupancyGrid& grid, const PointCloud& points, const Pose2& guess,
                    const ScanMatchOptions& options) {
  ScanMatch out;
  out.pose = guess;
  if (points.empty()) return out;

  NormalEquations current = build(grid, points, out.pose, guess, options);
  double damping = 1e-4;
  for (; out.iterations < options.maxIterations; ++out.iterations) {
    std::array<double, 3> step;
    if (!solve(current, damping, step)) break;
    const Pose2 candidate{out.pose.x + step[0], out.pose.y + step[1],
                          wrapAngle(out.pose.theta + step[2])};
    const NormalEquations next = build(grid, points, candidate, guess, options);
    if (next.cost < current.cost) {
      out.pose = candidate;
      current = next;
      damping = std::max(damping * 0.1, 1e-7);
      if (std::hypot(step[0], step[1]) < 1e-4 && std::abs(step[2]) < 1e-5) break;
    } else {
      damping *= 10.0;
      if (damping > 1e6) break;
    }
  }
  out.score = scanScore(grid, points, out.pose);
  return out;
}

double scanScore(const OccupancyGrid& grid, const PointCloud& points, const Pose2& pose) {
  if (points.empty()) return 0.0;
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  double sum = 0.0;
  for (const Vec2& p : points)
    sum += grid.probability(grid.cellIndex(pose.x + c * p.x - s * p.y),
                            grid.cellIndex(pose.y + s * p.x + c * p.y));
  return sum / points.size();
}

}  // namespace slam
