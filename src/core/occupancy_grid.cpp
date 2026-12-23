#include "core/occupancy_grid.hpp"

#include <algorithm>

namespace slam {
namespace {

constexpr double kMinProbability = 0.12;
constexpr double kMaxProbability = 0.97;

double logit(double p) { return std::log(p / (1.0 - p)); }

double logOddsStep() { return (logit(kMaxProbability) - logit(kMinProbability)) / 254.0; }

int stepsFor(double probability) {
  return static_cast<int>(std::lround(logit(probability) / logOddsStep()));
}

std::array<double, 256> makeProbabilityTable() {
  std::array<double, 256> table{};
  table[0] = kMinProbability;
  for (int v = 1; v < 256; ++v) {
    const double odds = std::exp(logit(kMinProbability) + (v - 1) * logOddsStep());
    table[v] = odds / (1.0 + odds);
  }
  return table;
}

// Byte that stands for a probability of one half.
int evenValue() { return 1 + static_cast<int>(std::lround(-logit(kMinProbability) / logOddsStep())); }

// Catmull-Rom spline through four samples, and its slope.
inline void cubic(double p0, double p1, double p2, double p3, double t, double& f, double& df) {
  const double a = 0.5 * (-p0 + 3.0 * p1 - 3.0 * p2 + p3);
  const double b = 0.5 * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3);
  const double c = 0.5 * (-p0 + p2);
  f = p1 + t * (c + t * (b + t * a));
  df = c + t * (2.0 * b + 3.0 * t * a);
}

}  // namespace

const std::array<double, 256> OccupancyGrid::kProbability = makeProbabilityTable();

OccupancyGrid::OccupancyGrid(const GridOptions& options)
    : options_(options),
      inverseResolution_(1.0 / options.resolution),
      hitStep_(std::max(1, stepsFor(options.hitProbability))),
      missStep_(std::min(-1, stepsFor(options.missProbability))) {}

void OccupancyGrid::resize(int minX, int minY, int maxX, int maxY) {
  const int width = maxX - minX, height = maxY - minY;
  std::vector<std::uint8_t> cells(static_cast<std::size_t>(width) * height, 0);
  const int x0 = std::max(minX, minX_), x1 = std::min(maxX, minX_ + width_);
  const int y0 = std::max(minY, minY_), y1 = std::min(maxY, minY_ + height_);
  if (x0 < x1) {
    for (int y = y0; y < y1; ++y) {
      const auto* from = &cells_[static_cast<std::size_t>(y - minY_) * width_ + (x0 - minX_)];
      std::copy(from, from + (x1 - x0),
                &cells[static_cast<std::size_t>(y - minY) * width + (x0 - minX)]);
    }
  }
  cells_.swap(cells);
  minX_ = minX;
  minY_ = minY;
  width_ = width;
  height_ = height;
  touched_.assign(cells_.size(), 0);
}

void OccupancyGrid::include(int cx, int cy) {
  if (cx >= minX_ && cy >= minY_ && cx < minX_ + width_ && cy < minY_ + height_) return;
  if (width_ == 0) {
    resize(cx - 32, cy - 32, cx + 32, cy + 32);
    return;
  }
  // Grow by at least half the current size, so that growing stays rare.
  int x0 = minX_, y0 = minY_, x1 = minX_ + width_, y1 = minY_ + height_;
  if (cx < x0) x0 = std::min(cx, x0 - width_ / 2);
  if (cy < y0) y0 = std::min(cy, y0 - height_ / 2);
  if (cx >= x1) x1 = std::max(cx + 1, x1 + width_ / 2);
  if (cy >= y1) y1 = std::max(cy + 1, y1 + height_ / 2);
  resize(x0, y0, x1, y1);
}

void OccupancyGrid::touch(int cx, int cy, int delta) {
  const std::size_t index = static_cast<std::size_t>(cy - minY_) * width_ + (cx - minX_);
  if (touched_[index]) return;
  touched_[index] = 1;
  touchedIndices_.push_back(index);
  static const int even = evenValue();
  const int current = cells_[index] == 0 ? even : cells_[index];
  cells_[index] = static_cast<std::uint8_t>(std::clamp(current + delta, 1, 255));
}

// Visits every cell the segment crosses, except the last one (Amanatides and Woo).
void OccupancyGrid::castRay(const Vec2& from, const Vec2& to) {
  int cx = cellIndex(from.x), cy = cellIndex(from.y);
  const int endX = cellIndex(to.x), endY = cellIndex(to.y);
  const double dx = to.x - from.x, dy = to.y - from.y;
  const int stepX = dx > 0 ? 1 : -1, stepY = dy > 0 ? 1 : -1;
  const double far = 1e30;
  const double res = options_.resolution;
  double nextX = dx != 0 ? ((cx + (stepX > 0 ? 1 : 0)) * res - from.x) / dx : far;
  double nextY = dy != 0 ? ((cy + (stepY > 0 ? 1 : 0)) * res - from.y) / dy : far;
  const double deltaX = dx != 0 ? res / std::abs(dx) : far;
  const double deltaY = dy != 0 ? res / std::abs(dy) : far;
  int remaining = std::abs(endX - cx) + std::abs(endY - cy);
  while (remaining-- > 0) {
    touch(cx, cy, missStep_);
    if (nextX < nextY) {
      nextX += deltaX;
      cx += stepX;
    } else {
      nextY += deltaY;
      cy += stepY;
    }
    // Rounding can lead past the end cell's row or column; stay inside the grid.
    if (cx < minX_ || cy < minY_ || cx >= minX_ + width_ || cy >= minY_ + height_) return;
  }
}

void OccupancyGrid::insert(const Scan& scan, const Pose2& pose) {
  const Vec2 origin = pose * scan.origin;
  include(cellIndex(origin.x), cellIndex(origin.y));
  PointCloud hits, misses;
  hits.reserve(scan.hits.size());
  misses.reserve(scan.misses.size());
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  auto transform = [&](const PointCloud& in, PointCloud& out) {
    for (const Vec2& p : in) {
      const Vec2 q{pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y};
      include(cellIndex(q.x), cellIndex(q.y));
      out.push_back(q);
    }
  };
  transform(scan.hits, hits);
  transform(scan.misses, misses);

  for (const Vec2& p : hits) touch(cellIndex(p.x), cellIndex(p.y), hitStep_);
  for (const Vec2& p : hits) castRay(origin, p);
  for (const Vec2& p : misses) castRay(origin, p);

  for (std::size_t index : touchedIndices_) touched_[index] = 0;
  touchedIndices_.clear();
}

OccupancyGrid::Sample OccupancyGrid::interpolate(double x, double y) const {
  const double u = x * inverseResolution_ - 0.5, v = y * inverseResolution_ - 0.5;
  const int cx = static_cast<int>(std::floor(u)), cy = static_cast<int>(std::floor(v));
  const double tx = u - cx, ty = v - cy;
  double row[4], slope[4];
  const int ix = cx - minX_, iy = cy - minY_;
  if (ix >= 1 && iy >= 1 && ix + 2 < width_ && iy + 2 < height_) {
    const std::uint8_t* p = &cells_[static_cast<std::size_t>(iy - 1) * width_ + ix - 1];
    for (int r = 0; r < 4; ++r, p += width_)
      cubic(kProbability[p[0]], kProbability[p[1]], kProbability[p[2]], kProbability[p[3]], tx,
            row[r], slope[r]);
  } else {
    for (int r = 0; r < 4; ++r)
      cubic(probability(cx - 1, cy + r - 1), probability(cx, cy + r - 1),
            probability(cx + 1, cy + r - 1), probability(cx + 2, cy + r - 1), tx, row[r], slope[r]);
  }
  Sample out;
  double unused;
  cubic(row[0], row[1], row[2], row[3], ty, out.value, out.dy);
  cubic(slope[0], slope[1], slope[2], slope[3], ty, out.dx, unused);
  out.dx *= inverseResolution_;
  out.dy *= inverseResolution_;
  return out;
}

void OccupancyGrid::crop() {
  int x0 = width_, y0 = height_, x1 = 0, y1 = 0;
  for (int y = 0; y < height_; ++y)
    for (int x = 0; x < width_; ++x)
      if (cells_[static_cast<std::size_t>(y) * width_ + x] != 0) {
        x0 = std::min(x0, x);
        x1 = std::max(x1, x + 1);
        y0 = std::min(y0, y);
        y1 = std::max(y1, y + 1);
      }
  if (x0 >= x1) return;
  resize(minX_ + x0, minY_ + y0, minX_ + x1, minY_ + y1);
  touched_.shrink_to_fit();
}

}  // namespace slam
