#include "check.hpp"
#include "core/loop_matcher.hpp"
#include "core/occupancy_grid.hpp"
#include "core/rng.hpp"
#include "core/scan_matcher.hpp"

using namespace slam;

namespace {

// A room 8 m by 6 m with a step in one wall, so that it has no symmetry.
double wallDistance(const Vec2& from, double angle) {
  const double dx = std::cos(angle), dy = std::sin(angle);
  const std::vector<Vec2> corners{{-4, -3}, {4, -3}, {4, 1}, {1, 1}, {1, 3}, {-4, 3}};
  double best = 1e9;
  for (std::size_t i = 0; i < corners.size(); ++i) {
    const Vec2 a = corners[i], e = corners[(i + 1) % corners.size()] - a;
    const double det = dx * e.y - dy * e.x;
    if (std::abs(det) < 1e-12) continue;
    const Vec2 d = a - from;
    const double t = (d.x * e.y - d.y * e.x) / det, u = (d.x * dy - d.y * dx) / det;
    if (t > 0 && u >= 0 && u <= 1) best = std::min(best, t);
  }
  return best;
}

Scan scanRoom(const Pose2& pose, double noise = 0.0, std::uint64_t seed = 1) {
  Rng rng(seed);
  Scan scan;
  for (int k = 0; k < 360; ++k) {
    const double a = k * kPi / 180.0;
    const double r = wallDistance(pose.translation(), pose.theta + a) + rng.gaussian(noise);
    scan.hits.push_back({r * std::cos(a), r * std::sin(a)});
  }
  return scan;
}

OccupancyGrid roomMap() {
  OccupancyGrid grid;
  Rng rng(4);
  for (int k = 0; k < 40; ++k) {
    const Pose2 pose{rng.uniform(-2, 0.5), rng.uniform(-2, 0.5), rng.uniform(-3, 3)};
    grid.insert(scanRoom(pose, 0.01, 100 + k), pose);
  }
  return grid;
}

}  // namespace

TEST(grid_marks_walls_occupied_and_rooms_free) {
  const OccupancyGrid grid = roomMap();
  auto at = [&](double x, double y) {
    return grid.probability(grid.cellIndex(x), grid.cellIndex(y));
  };
  CHECK(at(0, 0) < 0.3);
  CHECK(at(-2, 2) < 0.3);
  CHECK(!grid.known(grid.cellIndex(3), grid.cellIndex(2.5)));  // behind the step
  double wall = 0;
  for (double x : {3.96, 4.01, 4.06}) wall = std::max(wall, at(x, -1));
  CHECK(wall > 0.7);
}

TEST(grid_updates_each_cell_once_per_scan) {
  // Many beams pass the cells next to the scanner. They must count once.
  OccupancyGrid one, many;
  Scan single, fan;
  single.hits = {{2, 0.01}};
  for (int k = 0; k < 50; ++k) fan.hits.push_back({2, 0.01 + 0.0005 * k});
  one.insert(single, {});
  many.insert(fan, {});
  CHECK(one.value(1, 0) == many.value(1, 0));
  CHECK(one.value(40, 0) == many.value(40, 0));
}

TEST(grid_a_hit_wins_over_a_miss_in_the_same_scan) {
  OccupancyGrid grid;
  Scan scan;
  scan.hits = {{1.02, 0.02}, {3.02, 0.02}};  // the second beam passes the first hit
  grid.insert(scan, {});
  CHECK(grid.probability(20, 0) > 0.5);
  CHECK(grid.probability(30, 0) < 0.5);
}

TEST(grid_misses_clear_space_but_mark_nothing) {
  OccupancyGrid grid;
  Scan scan;
  scan.misses = {{3.02, 0.02}};
  grid.insert(scan, {});
  CHECK(grid.probability(30, 0) < 0.5);
  CHECK(!grid.known(60, 0));
}

TEST(grid_growth_and_crop_keep_contents) {
  OccupancyGrid grid;
  Scan scan;
  scan.hits = {{1, 1}, {-1, 2}, {0.5, -3}};
  grid.insert(scan, {});
  const int before = grid.value(grid.cellIndex(1), grid.cellIndex(1));
  Scan far;
  far.hits = {{40, -35}};
  OccupancyGrid grown = grid;
  grown.insert(far, {20, -20, 0});
  CHECK(grown.value(grid.cellIndex(1), grid.cellIndex(1)) == before);
  OccupancyGrid cropped = grid;
  cropped.crop();
  CHECK(cropped.width() < grid.width() || cropped.height() < grid.height());
  for (int y = -80; y < 80; ++y)
    for (int x = -80; x < 80; ++x) CHECK(cropped.value(x, y) == grid.value(x, y));
}

TEST(grid_interpolation_gradient_matches_finite_differences) {
  const OccupancyGrid grid = roomMap();
  Rng rng(9);
  const double h = 1e-6;
  for (int k = 0; k < 300; ++k) {
    const double x = rng.uniform(3.7, 4.2), y = rng.uniform(-3.2, 1);
    const auto s = grid.interpolate(x, y);
    CHECK_NEAR(s.dx, (grid.interpolate(x + h, y).value - grid.interpolate(x - h, y).value) / (2 * h),
               1e-3);
    CHECK_NEAR(s.dy, (grid.interpolate(x, y + h).value - grid.interpolate(x, y - h).value) / (2 * h),
               1e-3);
  }
}

TEST(scan_matcher_corrects_small_errors) {
  const OccupancyGrid grid = roomMap();
  Rng rng(17);
  ScanMatchOptions loose;
  loose.translationWeight = loose.rotationWeight = 0.1;
  for (int k = 0; k < 50; ++k) {
    const Pose2 truth{rng.uniform(-2, 0.5), rng.uniform(-2, 0.5), rng.uniform(-3, 3)};
    const Scan scan = scanRoom(truth, 0.01, 500 + k);
    const Pose2 guess = truth * Pose2{rng.uniform(-0.08, 0.08), rng.uniform(-0.08, 0.08),
                                      rng.uniform(-0.03, 0.03)};
    const ScanMatch m = matchScan(grid, scan.hits, guess, loose);
    const Pose2 error = truth.between(m.pose);
    CHECK(error.translation().norm() < 0.03);
    CHECK(std::abs(error.theta) < 0.01);
    CHECK(m.score > 0.6);
  }
}

TEST(loop_matcher_finds_a_scan_from_metres_away) {
  const OccupancyGrid grid = roomMap();
  const LoopMatcher matcher(grid);
  Rng rng(23);
  LoopSearchOptions options;
  options.linearWindow = 4;
  for (int k = 0; k < 15; ++k) {
    const Pose2 truth{rng.uniform(-2, 0.5), rng.uniform(-2, 0.5), rng.uniform(-3, 3)};
    const PointCloud points = adaptiveFilter(scanRoom(truth, 0.01, 900 + k).hits, 120, 0.5, 20);
    const Pose2 guess{truth.x + rng.uniform(-3.5, 3.5), truth.y + rng.uniform(-3.5, 3.5),
                      wrapAngle(truth.theta + rng.uniform(-0.45, 0.45))};
    const auto found = matcher.match(points, guess, options);
    CHECK(found.has_value());
    if (!found) continue;
    const Pose2 error = truth.between(found->pose);
    CHECK(error.translation().norm() < 0.2);
    CHECK(std::abs(error.theta) < 0.05);
  }
}

TEST(loop_matcher_agrees_with_exhaustive_search) {
  // With a single level there is nothing to prune: every pose is scored. The
  // pyramid has to reach the same best score with far less work.
  const OccupancyGrid grid = roomMap();
  const LoopMatcher pyramid(grid, 6), flat(grid, 1);
  LoopSearchOptions options;
  options.linearWindow = 1.5;
  options.angularWindow = 0.2;
  options.minScore = 0.1;
  Rng rng(31);
  for (int k = 0; k < 8; ++k) {
    const Pose2 truth{rng.uniform(-2, 0.5), rng.uniform(-2, 0.5), rng.uniform(-3, 3)};
    const PointCloud points = adaptiveFilter(scanRoom(truth, 0.01, 40 + k).hits, 80, 0.5, 20);
    const Pose2 guess = truth * Pose2{rng.uniform(-1, 1), rng.uniform(-1, 1), 0.1};
    const auto a = pyramid.match(points, guess, options);
    const auto b = flat.match(points, guess, options);
    CHECK(a && b);
    if (!a || !b) continue;
    CHECK(a->score == b->score);
    CHECK(a->evaluations * 5 < b->evaluations);
  }
}

TEST(loop_matcher_rejects_a_scan_from_elsewhere) {
  const LoopMatcher matcher(roomMap());
  PointCloud circle;
  for (int k = 0; k < 120; ++k) {
    const double a = 2 * kPi * k / 120;
    circle.push_back({1.7 * std::cos(a), 1.7 * std::sin(a)});
  }
  LoopSearchOptions options;
  options.linearWindow = 4;
  CHECK(!matcher.match(circle, {}, options).has_value());
}

TEST(adaptive_filter_respects_target_and_range) {
  const Scan scan = scanRoom({0, 0, 0});
  const PointCloud thin = adaptiveFilter(scan.hits, 100, 0.5, 30);
  CHECK(thin.size() >= 100 && thin.size() < 200);
  for (const Vec2& p : adaptiveFilter(scan.hits, 100, 0.5, 3.5)) CHECK(p.norm() <= 3.5);
}
