#include "core/scan.hpp"

#include <cstdint>
#include <unordered_set>

namespace slam {

PointCloud voxelFilter(const PointCloud& points, double cellSize) {
  PointCloud kept;
  std::unordered_set<std::int64_t> used;
  used.reserve(points.size());
  for (const Vec2& p : points) {
    const auto cx = static_cast<std::int64_t>(std::floor(p.x / cellSize));
    const auto cy = static_cast<std::int64_t>(std::floor(p.y / cellSize));
    if (used.insert(cx * 0x100000000LL + cy).second) kept.push_back(p);
  }
  return kept;
}

PointCloud adaptiveFilter(const PointCloud& points, int target, double maxCellSize,
                          double maxRange) {
  PointCloud near;
  near.reserve(points.size());
  for (const Vec2& p : points)
    if (p.norm() <= maxRange) near.push_back(p);
  if (static_cast<int>(near.size()) <= target) return near;

  PointCloud result = voxelFilter(near, maxCellSize);
  if (static_cast<int>(result.size()) >= target) return result;

  // Bisect between a size that keeps too few points and one that keeps enough.
  double enough = 0.0, tooFew = maxCellSize;
  result = near;
  for (int k = 0; k < 6; ++k) {
    const double middle = 0.5 * (enough + tooFew);
    PointCloud candidate = voxelFilter(near, middle);
    if (static_cast<int>(candidate.size()) >= target) {
      enough = middle;
      result = std::move(candidate);
    } else {
      tooFew = middle;
    }
  }
  return result;
}

}  // namespace slam
