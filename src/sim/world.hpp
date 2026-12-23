// A simulated building: boxes and round pillars, and a laser scanner's view of them.
#pragma once

#include <string>
#include <vector>

#include "core/geometry.hpp"

namespace slam {

struct Box {
  Vec2 center;
  double halfX = 0.5, halfY = 0.5;
  double angle = 0.0;
};

struct Pillar {
  Vec2 center;
  double radius = 0.2;
};

struct World {
  std::string name;
  std::vector<Box> boxes;
  std::vector<Pillar> pillars;
  std::vector<Vec2> doors;  // middles of the openings, which furniture keeps clear of
  Pose2 start;

  // Distance to the first thing hit in a direction, or `maxRange`.
  double raycast(const Vec2& from, double angle, double maxRange) const;
  // Distance from a point to the nearest thing; zero or less inside one.
  double clearance(const Vec2& p) const;
};

// Names of the built-in worlds, and the worlds themselves.
std::vector<std::string> worldNames();
World makeWorld(const std::string& name);

}  // namespace slam
