// Fine alignment of a scan with a map.
//
// Starting from a guess, moves the scan so that its points fall on cells that are
// likely occupied. This is a small least-squares problem in (x, y, theta), solved
// by Levenberg-Marquardt. It only works from a guess within a few cells of the
// answer; loop_matcher.hpp handles larger errors.
#pragma once

#include <array>

#include "core/geometry.hpp"
#include "core/occupancy_grid.hpp"

namespace slam {

struct ScanMatchOptions {
  // How strongly to hold on to the guess, relative to the scan. Matters where the
  // scan does not fix the pose, such as along a bare corridor.
  double translationWeight = 5.0;   // per metre
  double rotationWeight = 5.0;      // per radian
  int maxIterations = 20;
  // Before the fine step, headings this far to both sides of the guess are tried. A
  // small error in heading moves far points by more than the fine step can see.
  double turnWindow = 0.0;     // radians, 0 for none
  double turnStep = 0.0125;
};

struct ScanMatch {
  Pose2 pose;
  double score = 0.0;  // mean occupancy under the points, 0 to 1
  int iterations = 0;
};

ScanMatch matchScan(const OccupancyGrid& grid, const PointCloud& points, const Pose2& guess,
                    const ScanMatchOptions& options = {});

// How firmly the map holds the scan in place at a matched pose, as an information
// matrix over (x, y, theta) in the scan's frame. Down a bare corridor the entry
// along the corridor is close to zero: the scan would fit just as well a metre on.
std::array<double, 9> matchInformation(const OccupancyGrid& grid, const PointCloud& points,
                                       const Pose2& pose);

// Share of the beams that cannot be true if the map is right and the scan was taken
// at `pose`: beams that pass through a wall, or end where the map shows open floor.
// A false match in a look-alike place can score well on the walls that do line up,
// but it has many of these.
double contradiction(const OccupancyGrid& grid, const PointCloud& points, const Pose2& pose);

// Mean occupancy under the points at a pose.
double scanScore(const OccupancyGrid& grid, const PointCloud& points, const Pose2& pose);

}  // namespace slam
