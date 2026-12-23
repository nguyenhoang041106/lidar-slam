// Fine alignment of a scan with a map.
//
// Starting from a guess, moves the scan so that its points fall on cells that are
// likely occupied. This is a small least-squares problem in (x, y, theta), solved
// by Levenberg-Marquardt. It only works from a guess within a few cells of the
// answer; loop_matcher.hpp handles larger errors.
#pragma once

#include "core/geometry.hpp"
#include "core/occupancy_grid.hpp"

namespace slam {

struct ScanMatchOptions {
  // How strongly to hold on to the guess, relative to the scan. Matters where the
  // scan does not fix the pose, such as along a bare corridor.
  double translationWeight = 5.0;   // per metre
  double rotationWeight = 5.0;      // per radian
  int maxIterations = 20;
};

struct ScanMatch {
  Pose2 pose;
  double score = 0.0;  // mean occupancy under the points, 0 to 1
  int iterations = 0;
};

ScanMatch matchScan(const OccupancyGrid& grid, const PointCloud& points, const Pose2& guess,
                    const ScanMatchOptions& options = {});

// Mean occupancy under the points at a pose.
double scanScore(const OccupancyGrid& grid, const PointCloud& points, const Pose2& pose);

}  // namespace slam
