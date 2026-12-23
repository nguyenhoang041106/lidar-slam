// One sweep of a laser scanner, in the robot's own coordinates.
#pragma once

#include "core/geometry.hpp"

namespace slam {

struct Scan {
  double time = 0.0;   // seconds
  Vec2 origin;         // where the scanner sits on the robot
  PointCloud hits;     // points where a beam met something
  PointCloud misses;   // ends of beams that met nothing: space known to be free
};

// Keeps one point (the first) from each square cell of the given size.
PointCloud voxelFilter(const PointCloud& points, double cellSize);

// Thins a cloud to roughly `target` evenly spread points: the coarsest voxel size
// up to `maxCellSize` that still leaves at least that many. Points further than
// `maxRange` are dropped first.
PointCloud adaptiveFilter(const PointCloud& points, int target, double maxCellSize,
                          double maxRange);

}  // namespace slam
