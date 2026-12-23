#include "core/loop_matcher.hpp"

#include <algorithm>

namespace slam {
namespace {

int floorHalf(int v) { return v >= 0 ? v / 2 : (v - 1) / 2; }

// Maximum over each window of `size` consecutive samples, `stride` apart. Output k
// covers inputs k - size + 1 to k, so there are count + size - 1 outputs.
void slidingMaximum(const std::uint8_t* in, int count, int stride, int size, std::uint8_t* out,
                    int outStride, std::vector<int>& queue) {
  queue.clear();
  std::size_t head = 0;
  for (int k = 0; k < count + size - 1; ++k) {
    if (k < count) {
      while (queue.size() > head && in[queue.back() * stride] <= in[k * stride]) queue.pop_back();
      queue.push_back(k);
    }
    if (queue[head] <= k - size) ++head;
    out[k * outStride] = in[queue[head] * stride];
  }
}

}  // namespace

LoopMatcher::LoopMatcher(const OccupancyGrid& grid, int levels)
    : resolution_(2.0 * grid.resolution()) {
  // Level 0: pairs of cells joined, probabilities scaled to a byte.
  Level base;
  base.minX = floorHalf(grid.minX());
  base.minY = floorHalf(grid.minY());
  base.width = floorHalf(grid.minX() + grid.width() - 1) - base.minX + 1;
  base.height = floorHalf(grid.minY() + grid.height() - 1) - base.minY + 1;
  base.cells.assign(static_cast<std::size_t>(base.width) * base.height, 0);
  for (int y = 0; y < grid.height(); ++y)
    for (int x = 0; x < grid.width(); ++x) {
      const std::uint8_t raw = grid.cells()[static_cast<std::size_t>(y) * grid.width() + x];
      const auto p = static_cast<std::uint8_t>(OccupancyGrid::kProbability[raw] * 255.0);
      const int cx = floorHalf(x + grid.minX()) - base.minX;
      const int cy = floorHalf(y + grid.minY()) - base.minY;
      auto& cell = base.cells[static_cast<std::size_t>(cy) * base.width + cx];
      cell = std::max(cell, p);
    }
  levels_.push_back(std::move(base));

  std::vector<int> queue;
  for (int h = 1; h < levels; ++h) {
    // The cell at (x, y) of level h covers [x, x + 2^h) in both directions.
    const Level& from = levels_[0];
    const int size = 1 << h;
    Level level;
    level.minX = from.minX - size + 1;
    level.minY = from.minY - size + 1;
    level.width = from.width + size - 1;
    level.height = from.height + size - 1;
    std::vector<std::uint8_t> rows(static_cast<std::size_t>(level.width) * from.height);
    for (int y = 0; y < from.height; ++y)
      slidingMaximum(&from.cells[static_cast<std::size_t>(y) * from.width], from.width, 1, size,
                     &rows[static_cast<std::size_t>(y) * level.width], 1, queue);
    level.cells.resize(static_cast<std::size_t>(level.width) * level.height);
    for (int x = 0; x < level.width; ++x)
      slidingMaximum(&rows[x], from.height, level.width, size, &level.cells[x], level.width,
                     queue);
    levels_.push_back(std::move(level));
  }
}

std::size_t LoopMatcher::memoryBytes() const {
  std::size_t sum = 0;
  for (const auto& level : levels_) sum += level.cells.size();
  return sum;
}

int LoopMatcher::score(const std::vector<Cell>& cells, int level, int dx, int dy) const {
  const Level& map = levels_[level];
  int sum = 0;
  for (const Cell& c : cells) sum += map.at(c.x + dx, c.y + dy);
  return sum;
}

void LoopMatcher::descend(const std::vector<std::vector<Cell>>& rotations,
                          const std::vector<Candidate>& candidates, int level, int window,
                          Candidate& best, std::int64_t& evaluations) const {
  for (const Candidate& c : candidates) {
    if (c.sum <= best.sum) return;  // sorted, so nothing better follows
    if (level == 0) {
      best = c;
      return;
    }
    const int half = 1 << (level - 1);
    std::vector<Candidate> children;
    for (int ox : {0, half})
      for (int oy : {0, half}) {
        if (c.dx + ox > window || c.dy + oy > window) continue;
        Candidate child{c.rotation, c.dx + ox, c.dy + oy, 0};
        child.sum = score(rotations[c.rotation], level - 1, child.dx, child.dy);
        ++evaluations;
        children.push_back(child);
      }
    std::sort(children.begin(), children.end(),
              [](const Candidate& a, const Candidate& b) { return a.sum > b.sum; });
    descend(rotations, children, level - 1, window, best, evaluations);
  }
}

std::optional<LoopMatch> LoopMatcher::match(const PointCloud& points, const Pose2& guess,
                                            const LoopSearchOptions& options) const {
  if (points.empty()) return std::nullopt;
  double reach = 3.0 * resolution_;
  for (const Vec2& p : points) reach = std::max(reach, p.norm());

  // One rotation step moves the furthest point by one cell.
  const double angularStep =
      std::acos(1.0 - resolution_ * resolution_ / (2.0 * reach * reach));
  const int turns = static_cast<int>(std::ceil(options.angularWindow / angularStep));
  std::vector<std::vector<Cell>> rotations;
  std::vector<double> angles;
  for (int k = -turns; k <= turns; ++k) {
    const double angle = guess.theta + k * angularStep;
    const double c = std::cos(angle), s = std::sin(angle);
    std::vector<Cell> cells;
    cells.reserve(points.size());
    for (const Vec2& p : points)
      cells.push_back({static_cast<int>(std::floor((guess.x + c * p.x - s * p.y) / resolution_)),
                       static_cast<int>(std::floor((guess.y + s * p.x + c * p.y) / resolution_))});
    rotations.push_back(std::move(cells));
    angles.push_back(angle);
  }

  const int window = static_cast<int>(std::ceil(options.linearWindow / resolution_));
  const int top = static_cast<int>(levels_.size()) - 1;
  const int stride = 1 << top;
  LoopMatch out;
  std::vector<Candidate> candidates;
  for (int r = 0; r < static_cast<int>(rotations.size()); ++r)
    for (int dx = -window; dx <= window; dx += stride)
      for (int dy = -window; dy <= window; dy += stride) {
        candidates.push_back({r, dx, dy, score(rotations[r], top, dx, dy)});
        ++out.evaluations;
      }
  std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.sum > b.sum; });

  const double full = 255.0 * points.size();
  Candidate best{-1, 0, 0, static_cast<int>(options.minScore * full)};
  descend(rotations, candidates, top, window, best, out.evaluations);
  if (best.rotation < 0) return std::nullopt;
  out.pose = {guess.x + best.dx * resolution_, guess.y + best.dy * resolution_,
              wrapAngle(angles[best.rotation])};
  out.score = best.sum / full;
  return out;
}

}  // namespace slam
