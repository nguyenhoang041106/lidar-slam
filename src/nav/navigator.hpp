// Drives a robot through a map that is still being drawn.
//
// Plans with Dijkstra's algorithm over the map's cells, keeping clear of walls.
// With no goal given it explores: it heads for a frontier, a place where known free
// space borders on the unknown, until none is left within reach (Yamauchi 1997).
// It only uses the robot's own estimates, never the simulator's truth.
#pragma once

#include <optional>
#include <vector>

#include "core/occupancy_grid.hpp"
#include "core/scan.hpp"
#include "sim/robot.hpp"

namespace slam {

struct NavigatorOptions {
  double robotRadius = 0.25;
  double margin = 0.07;           // extra room beyond the radius that is never entered
  double comfort = 0.7;           // walls closer than this make a path longer
  double cruiseSpeed = 0.9;
  double replanSeconds = 1.0;
  int minFrontierCells = 3;       // few: seen from the side, a doorway shows only a few
};

class Navigator {
 public:
  explicit Navigator(const NavigatorOptions& options = {});

  // Goal to drive to. Without one the robot explores.
  void setGoal(std::optional<Vec2> goal);
  const std::optional<Vec2>& goal() const { return goal_; }

  // Next command, given the map, the estimated pose and the newest scan.
  Command update(const OccupancyGrid& map, const Pose2& pose, const Scan& scan, double time);

  const std::vector<Vec2>& path() const { return path_; }  // in map coordinates
  bool explored() const { return explored_; }  // no frontier left to visit

 private:
  bool plan(const OccupancyGrid& map, const Pose2& pose);
  Command follow(const Pose2& pose, const Scan& scan) const;

  NavigatorOptions options_;
  std::optional<Vec2> goal_;
  std::vector<Vec2> path_;
  double plannedAt_ = -1e9;
  double recoverUntil_ = -1e9;
  Vec2 progressAt_;
  double progressTime_ = 0.0;
  int emptyPlans_ = 0;
  bool explored_ = false;
};

}  // namespace slam
