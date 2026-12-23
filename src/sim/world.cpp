#include "sim/world.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <utility>

#include "core/rng.hpp"

namespace slam {
namespace {

constexpr double kWall = 0.08;  // half thickness

struct Gap {
  double from, to;
};

// A straight wall along x or y, with door openings given along its length.
void wall(World& w, bool alongX, double fixed, double from, double to,
          std::vector<Gap> gaps = {}) {
  std::sort(gaps.begin(), gaps.end(), [](const Gap& a, const Gap& b) { return a.from < b.from; });
  for (const Gap& gap : gaps) {
    const double mid = 0.5 * (gap.from + gap.to);
    w.doors.push_back(alongX ? Vec2{mid, fixed} : Vec2{fixed, mid});
  }
  gaps.push_back({to, to});
  double at = from;
  for (const Gap& gap : gaps) {
    if (gap.from > at) {
      const double mid = 0.5 * (at + gap.from), half = 0.5 * (gap.from - at);
      if (alongX)
        w.boxes.push_back({{mid, fixed}, half, kWall, 0.0});
      else
        w.boxes.push_back({{fixed, mid}, kWall, half, 0.0});
    }
    at = gap.to;
  }
}

Gap door(double middle, double width = 1.1) { return {middle - width / 2, middle + width / 2}; }

void outerWalls(World& w, double x0, double y0, double x1, double y1) {
  wall(w, true, y0, x0, x1);
  wall(w, true, y1, x0, x1);
  wall(w, false, x0, y0, y1);
  wall(w, false, x1, y0, y1);
}

// Drops boxes at random in a rectangle, away from each other and from `keepClear`.
void furnish(World& w, Rng& rng, double x0, double y0, double x1, double y1, int count) {
  for (int placed = 0, tries = 0; placed < count && tries < 200; ++tries) {
    Box box{{rng.uniform(x0, x1), rng.uniform(y0, y1)}, rng.uniform(0.25, 0.8),
            rng.uniform(0.2, 0.45), rng.uniform() < 0.6 ? 0.0 : rng.uniform(0, kPi)};
    const double reach = std::hypot(box.halfX, box.halfY);
    if (w.clearance(box.center) < reach + 0.75) continue;
    const bool blocksDoor = std::any_of(w.doors.begin(), w.doors.end(), [&](const Vec2& door) {
      return (door - box.center).norm() < reach + 1.1;
    });
    if (blocksDoor) continue;
    w.boxes.push_back(box);
    ++placed;
  }
}

// Offices on both sides of a corridor that runs round a central block. One lap is
// about 90 m, long enough for small errors to add up before the loop closes.
World office() {
  World w;
  w.name = "office";
  Rng rng(7);
  outerWalls(w, 0, 0, 44, 30);

  // Corridor: between the outer rooms (5.5 m deep) and the central block.
  const double depth = 5.5, corridor = 2.2;
  const double x0 = depth, x1 = 44 - depth, y0 = depth, y1 = 30 - depth;
  wall(w, true, y0, x0, x1, {door(8), door(14.5), door(22), door(28), door(35.5)});
  wall(w, true, y1, x0, x1, {door(9.5), door(17), door(25), door(33)});
  wall(w, false, x0, y0, y1, {door(9.5), door(16), door(21)});
  wall(w, false, x1, y0, y1, {door(8.5), door(19)});

  // Partitions between the outer rooms. Corner rooms join two sides.
  for (double x : {11.0, 18.0, 25.0, 31.5}) wall(w, false, x, 0, y0);
  for (double x : {13.5, 21.0, 29.0}) wall(w, false, x, y1, 30);
  wall(w, true, 13, 0, x0);
  wall(w, true, 18.5, 0, x0);
  wall(w, true, 14, x1, 44);

  // Central block.
  const double ix0 = x0 + corridor, ix1 = x1 - corridor, iy0 = y0 + corridor,
               iy1 = y1 - corridor;
  wall(w, true, iy0, ix0, ix1, {door(12), door(30)});
  wall(w, true, iy1, ix0, ix1, {door(20)});
  wall(w, false, ix0, iy0, iy1);
  wall(w, false, ix1, iy0, iy1, {door(15)});
  wall(w, false, 17, iy0, iy1, {door(11)});
  wall(w, false, 25.5, iy0, iy1);
  for (double x : {28.5, 33.0})
    for (double y : {11.5, 18.5}) w.pillars.push_back({{x, y}, 0.3});

  furnish(w, rng, 0.8, 0.8, 43.2, y0 - 0.5, 16);
  furnish(w, rng, 0.8, y1 + 0.5, 43.2, 29.2, 14);
  furnish(w, rng, 0.8, y0, x0 - 0.5, y1, 6);
  furnish(w, rng, x1 + 0.5, y0, 43.2, y1, 6);
  furnish(w, rng, ix0 + 0.5, iy0 + 0.5, ix1 - 0.5, iy1 - 0.5, 14);
  w.start = {6.6, 6.6, 0.4};
  return w;
}

// Rows of identical racks. Every aisle looks like the next one, which is the hard
// case for recognising places.
World warehouse() {
  World w;
  w.name = "warehouse";
  Rng rng(11);
  outerWalls(w, 0, 0, 42, 26);
  for (int row = 0; row < 6; ++row) {
    const double y = 5.0 + row * 3.2;
    w.boxes.push_back({{12.5, y}, 6.5, 0.55, 0.0});
    w.boxes.push_back({{29.5, y}, 6.5, 0.55, 0.0});
  }
  // Loading bays, a packing area and stray pallets make places tell apart.
  for (double x : {8.0, 16.0, 24.0, 32.0}) w.boxes.push_back({{x, 0.5}, 1.2, 0.5, 0.0});
  wall(w, false, 38.5, 0, 6, {door(4.5, 1.4)});
  w.boxes.push_back({{40.6, 13}, 0.6, 2.0, 0.0});
  w.boxes.push_back({{1.6, 23.6}, 0.8, 0.8, 0.5});
  for (double y : {8.0, 16.0}) w.pillars.push_back({{2.6, y}, 0.35});
  furnish(w, rng, 1, 1, 41, 3.3, 5);
  furnish(w, rng, 1, 23.2, 41, 25.2, 5);
  furnish(w, rng, 37.2, 5, 41, 22, 3);
  furnish(w, rng, 1, 5, 4.5, 22, 2);
  w.start = {4.2, 3.0, 0.0};
  return w;
}

// Two galleries joined by long bare corridors. Seen from inside, one stretch of
// corridor is just like the next, so the laser cannot tell how far along it is.
World corridors() {
  World w;
  w.name = "corridors";
  Rng rng(3);
  outerWalls(w, 0, 0, 56, 24);
  wall(w, false, 11, 0, 24, {{1.2, 3.2}, {20.8, 22.8}});
  wall(w, false, 45, 0, 24, {{1.2, 3.2}, {20.8, 22.8}});
  for (double y : {1.2, 3.2, 20.8, 22.8}) wall(w, true, y, 11, 45);
  w.pillars.push_back({{3.6, 7}, 0.4});
  w.pillars.push_back({{7.4, 7}, 0.4});
  w.pillars.push_back({{3.6, 17}, 0.4});
  w.pillars.push_back({{50, 12}, 0.9});
  wall(w, true, 12, 0, 7, {door(3, 1.4)});
  w.boxes.push_back({{52.5, 5.5}, 1.4, 0.5, 0.7});
  w.boxes.push_back({{48.5, 18.5}, 1.1, 0.6, -0.4});
  furnish(w, rng, 1, 1, 10, 23, 6);
  furnish(w, rng, 46, 1, 55, 23, 6);
  w.start = {5.5, 9.5, 0.0};
  return w;
}

}  // namespace

double World::raycast(const Vec2& from, double angle, double maxRange) const {
  double best = maxRange;
  const Vec2 dir{std::cos(angle), std::sin(angle)};
  for (const Box& box : boxes) {
    // Slab test in the box's own axes.
    const double c = std::cos(box.angle), s = std::sin(box.angle);
    const Vec2 o = from - box.center;
    const double ox = c * o.x + s * o.y, oy = -s * o.x + c * o.y;
    const double dx = c * dir.x + s * dir.y, dy = -s * dir.x + c * dir.y;
    double near = -1e300, far = 1e300;
    bool miss = false;
    for (const auto& [p, d, h] : {std::array{ox, dx, box.halfX}, std::array{oy, dy, box.halfY}}) {
      if (std::abs(d) < 1e-12) {
        if (std::abs(p) > h) miss = true;
        continue;
      }
      const double t1 = (-h - p) / d, t2 = (h - p) / d;
      near = std::max(near, std::min(t1, t2));
      far = std::min(far, std::max(t1, t2));
    }
    if (!miss && near <= far && near > 0.0) best = std::min(best, near);
  }
  for (const Pillar& pillar : pillars) {
    const Vec2 o = pillar.center - from;
    const double along = o.dot(dir), across = o.cross(dir);
    const double inside = pillar.radius * pillar.radius - across * across;
    if (inside < 0.0) continue;
    const double t = along - std::sqrt(inside);
    if (t > 0.0) best = std::min(best, t);
  }
  return best;
}

double World::clearance(const Vec2& p) const {
  double best = 1e300;
  for (const Box& box : boxes) {
    const double c = std::cos(box.angle), s = std::sin(box.angle);
    const Vec2 o = p - box.center;
    const double ox = std::abs(c * o.x + s * o.y) - box.halfX;
    const double oy = std::abs(-s * o.x + c * o.y) - box.halfY;
    best = std::min(best, std::hypot(std::max(ox, 0.0), std::max(oy, 0.0)) +
                              std::min(std::max(ox, oy), 0.0));
  }
  for (const Pillar& pillar : pillars)
    best = std::min(best, (p - pillar.center).norm() - pillar.radius);
  return best;
}

std::vector<std::string> worldNames() { return {"office", "warehouse", "corridors"}; }

World makeWorld(const std::string& name) {
  if (name == "office") return office();
  if (name == "warehouse") return warehouse();
  if (name == "corridors") return corridors();
  throw std::invalid_argument("unknown world: " + name);
}

}  // namespace slam
