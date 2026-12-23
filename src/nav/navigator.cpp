#include "nav/navigator.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <queue>

namespace slam {
namespace {

constexpr float kFar = std::numeric_limits<float>::max();

struct Field {
  int width, height;
  std::vector<float> clearance;  // metres to the nearest occupied cell, capped
};

// Distance to the nearest occupied cell, by brushing a disc around each wall cell.
Field clearanceField(const OccupancyGrid& map, double limit) {
  Field f{map.width(), map.height(), {}};
  f.clearance.assign(static_cast<std::size_t>(f.width) * f.height, static_cast<float>(limit));
  const double res = map.resolution();
  const int reach = static_cast<int>(std::ceil(limit / res));
  const int side = 2 * reach + 1;
  std::vector<float> brush(static_cast<std::size_t>(side) * side);
  for (int dy = -reach; dy <= reach; ++dy)
    for (int dx = -reach; dx <= reach; ++dx)
      brush[static_cast<std::size_t>(dy + reach) * side + dx + reach] =
          static_cast<float>(std::hypot(dx, dy) * res);
  auto occupied = [&](int x, int y) {
    return x >= 0 && y >= 0 && x < f.width && y < f.height &&
           OccupancyGrid::kProbability[map.cells()[static_cast<std::size_t>(y) * f.width + x]] >
               0.5;
  };
  for (int y = 0; y < f.height; ++y)
    for (int x = 0; x < f.width; ++x) {
      if (!occupied(x, y)) continue;
      // Cells inside a wall add nothing beyond themselves.
      const bool edge = !(occupied(x - 1, y) && occupied(x + 1, y) && occupied(x, y - 1) &&
                          occupied(x, y + 1));
      const int r = edge ? reach : 0;
      const int x0 = std::max(0, x - r), x1 = std::min(f.width - 1, x + r);
      for (int cy = std::max(0, y - r); cy <= std::min(f.height - 1, y + r); ++cy) {
        float* row = &f.clearance[static_cast<std::size_t>(cy) * f.width];
        const float* distance = &brush[static_cast<std::size_t>(cy - y + reach) * side];
        for (int cx = x0; cx <= x1; ++cx) row[cx] = std::min(row[cx], distance[cx - x + reach]);
      }
    }
  return f;
}

}  // namespace

Navigator::Navigator(const NavigatorOptions& options) : options_(options) {}

void Navigator::setGoal(std::optional<Vec2> goal) {
  goal_ = goal;
  path_.clear();
  plannedAt_ = -1e9;
  emptyPlans_ = 0;
  explored_ = false;
}

bool Navigator::plan(const OccupancyGrid& map, const Pose2& pose) {
  path_.clear();
  if (map.width() == 0) return false;
  const Field field = clearanceField(map, options_.comfort);
  const int w = field.width, h = field.height;
  const double res = map.resolution();
  const int sx = map.cellIndex(pose.x) - map.minX(), sy = map.cellIndex(pose.y) - map.minY();
  if (sx < 0 || sy < 0 || sx >= w || sy >= h) return false;
  auto index = [w](int x, int y) { return static_cast<std::size_t>(y) * w + x; };
  const double hard = options_.robotRadius + options_.margin;

  // Shortest way from the robot to every cell. Near walls a metre counts as more.
  std::vector<float> cost(field.clearance.size(), kFar);
  std::vector<std::int32_t> parent(field.clearance.size(), -1);
  using Entry = std::pair<float, std::int32_t>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
  const std::size_t startIndex = index(sx, sy);
  cost[startIndex] = 0.0f;
  open.push({0.0f, static_cast<std::int32_t>(startIndex)});
  static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  while (!open.empty()) {
    const auto [c, at] = open.top();
    open.pop();
    if (c > cost[at]) continue;
    const int x = at % w, y = at / w;
    for (int k = 0; k < 8; ++k) {
      const int nx = x + kDx[k], ny = y + kDy[k];
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
      const std::size_t n = index(nx, ny);
      const std::uint8_t raw = map.cells()[n];
      if (raw == 0 || OccupancyGrid::kProbability[raw] > 0.5) continue;
      const double room = field.clearance[n];
      // A robot that starts too close to a wall may move away from it.
      if (room < hard && room <= field.clearance[at]) continue;
      const double crowding = std::max(0.0, (options_.comfort - room) / options_.comfort);
      const double step = (k < 4 ? 1.0 : 1.41421356) * res * (1.0 + 4.0 * crowding);
      const float next = c + static_cast<float>(step);
      if (next < cost[n]) {
        cost[n] = next;
        parent[n] = at;
        open.push({next, static_cast<std::int32_t>(n)});
      }
    }
  }

  std::size_t target = 0;
  bool found = false;
  if (goal_) {
    // The reachable cell nearest to the goal.
    double best = 1e300;
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x) {
        if (cost[index(x, y)] == kFar) continue;
        const double d = std::hypot((x + map.minX() + 0.5) * res - goal_->x,
                                    (y + map.minY() + 0.5) * res - goal_->y);
        if (d < best) {
          best = d;
          target = index(x, y);
          found = true;
        }
      }
  } else {
    // Frontiers: reachable cells next to unknown ones, grouped into clusters.
    enum class Mark { None, Frontier, Clustered };
    std::vector<Mark> frontier(cost.size(), Mark::None);
    for (int y = 1; y + 1 < h; ++y)
      for (int x = 1; x + 1 < w; ++x) {
        if (cost[index(x, y)] == kFar) continue;
        for (int k = 0; k < 4; ++k)
          if (map.cells()[index(x + kDx[k], y + kDy[k])] == 0)
            frontier[index(x, y)] = Mark::Frontier;
      }
    double best = 1e300;
    std::vector<std::size_t> cluster;
    for (std::size_t first = 0; first < frontier.size(); ++first) {
      if (frontier[first] != Mark::Frontier) continue;
      cluster.assign(1, first);
      frontier[first] = Mark::Clustered;
      std::size_t nearest = first;
      for (std::size_t k = 0; k < cluster.size(); ++k) {
        const int x = static_cast<int>(cluster[k] % w), y = static_cast<int>(cluster[k] / w);
        if (cost[cluster[k]] < cost[nearest]) nearest = cluster[k];
        for (int j = 0; j < 8; ++j) {
          const int nx = x + kDx[j], ny = y + kDy[j];
          if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
          if (frontier[index(nx, ny)] != Mark::Frontier) continue;
          frontier[index(nx, ny)] = Mark::Clustered;
          cluster.push_back(index(nx, ny));
        }
      }
      if (static_cast<int>(cluster.size()) < options_.minFrontierCells) continue;
      // Near ones first, with some preference for wide openings and for ahead.
      const double fx = (static_cast<int>(nearest % w) + map.minX() + 0.5) * res - pose.x;
      const double fy = (static_cast<int>(nearest / w) + map.minY() + 0.5) * res - pose.y;
      const double bearing = std::abs(wrapAngle(std::atan2(fy, fx) - pose.theta));
      const double value =
          cost[nearest] + 0.8 * bearing - 0.5 * std::min(4.0, cluster.size() * res);
      if (value < best) {
        best = value;
        target = nearest;
        found = true;
      }
    }
  }
  if (!found) return false;

  for (std::int32_t at = static_cast<std::int32_t>(target); at >= 0; at = parent[at])
    path_.push_back({(at % w + map.minX() + 0.5) * res, (at / w + map.minY() + 0.5) * res});
  std::reverse(path_.begin(), path_.end());
  return true;
}

Command Navigator::follow(const Pose2& pose, const Scan& scan) const {
  // Aim for a point a little way along the path.
  std::size_t nearest = 0;
  for (std::size_t k = 1; k < path_.size(); ++k)
    if ((path_[k] - pose.translation()).norm() < (path_[nearest] - pose.translation()).norm())
      nearest = k;
  std::size_t ahead = nearest;
  while (ahead + 1 < path_.size() && (path_[ahead] - pose.translation()).norm() < 0.6) ++ahead;
  const Vec2 aim = pose.inverse() * path_[ahead];
  const double bearing = std::atan2(aim.y, aim.x);

  Command command;
  command.turn = 2.5 * bearing;
  if (std::abs(bearing) < 0.9) {
    command.speed = options_.cruiseSpeed * std::max(0.0, 1.0 - std::abs(bearing) / 0.9);
    const double left = (path_.back() - pose.translation()).norm();
    if (goal_) command.speed = std::min(command.speed, 0.15 + left);
  }
  // Slow down for whatever the laser sees straight ahead.
  double free = 10.0;
  for (const Vec2& p : scan.hits)
    if (p.x > 0.0 && std::abs(p.y) < options_.robotRadius + 0.03) free = std::min(free, p.x);
  free -= options_.robotRadius;
  command.speed = std::min(command.speed, std::max(0.0, 1.2 * (free - 0.05)));
  return command;
}

Command Navigator::update(const OccupancyGrid& map, const Pose2& pose, const Scan& scan,
                          double time) {
  // Stuck: back away from whatever is nearest for a moment.
  if ((pose.translation() - progressAt_).norm() > 0.15) {
    progressAt_ = pose.translation();
    progressTime_ = time;
  }
  if (time < recoverUntil_) {
    Vec2 away;
    for (const Vec2& p : scan.hits) {
      const double d = p.norm();
      if (d > 0.0 && d < 1.0) away = away - p * (1.0 / (d * d * d));
    }
    const double bearing = std::atan2(away.y, away.x);
    if (std::abs(bearing) > kPi / 2) return {-0.25, 1.5 * wrapAngle(bearing + kPi)};
    return {0.25, 1.5 * bearing};
  }

  if (time - plannedAt_ >= options_.replanSeconds) {
    plannedAt_ = time;
    if (plan(map, pose)) {
      emptyPlans_ = 0;
    } else {
      ++emptyPlans_;
      if (!goal_ && emptyPlans_ >= 3) explored_ = true;
    }
  }
  if (path_.empty()) {
    progressTime_ = time;
    return {0.0, explored_ || goal_ ? 0.0 : 0.6};
  }
  const bool arrived = (path_.back() - pose.translation()).norm() < 0.25;
  if (arrived) {
    progressTime_ = time;
    if (goal_) return {};
    plannedAt_ = std::min(plannedAt_, time - options_.replanSeconds + 0.3);
    return {0.0, 0.6};
  }
  if (time - progressTime_ > 6.0) {
    recoverUntil_ = time + 1.2;
    progressTime_ = time;
    plannedAt_ = -1e9;
  }
  return follow(pose, scan);
}

}  // namespace slam
