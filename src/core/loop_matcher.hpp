// Finds a scan in a map when the starting guess may be metres off.
//
// Trying every pose in the search window would take millions of evaluations.
// Branch and bound gets the same answer from a fraction of them (Olson 2009; Hess
// et al. 2016). The map is precomputed at several levels, where a cell of level h
// holds the highest occupancy of the 2^h x 2^h cells it stands for. Scoring a scan
// against level h therefore gives an upper bound for 2^h x 2^h neighbouring poses
// at once. If that bound is below the best pose found so far, the whole block is
// skipped; otherwise it is split in four.
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "core/occupancy_grid.hpp"

namespace slam {

struct LoopSearchOptions {
  double linearWindow = 7.0;    // metres to each side of the guess
  double angularWindow = 0.52;  // radians to each side of the guess
  double minScore = 0.55;       // mean occupancy a match has to reach
};

struct LoopMatch {
  Pose2 pose;
  double score = 0.0;
  std::int64_t evaluations = 0;  // scans scored, at any level
};

class LoopMatcher {
 public:
  // Searches at twice the cell size of `grid`; refine the result with matchScan.
  explicit LoopMatcher(const OccupancyGrid& grid, int levels = 7);

  // Best pose in the window, or nothing if no pose reaches the minimum score.
  std::optional<LoopMatch> match(const PointCloud& points, const Pose2& guess,
                                 const LoopSearchOptions& options) const;

  double resolution() const { return resolution_; }
  std::size_t memoryBytes() const;

 private:
  struct Level {
    int minX, minY, width, height;
    std::vector<std::uint8_t> cells;
    int at(int cx, int cy) const {
      const unsigned x = static_cast<unsigned>(cx - minX), y = static_cast<unsigned>(cy - minY);
      if (x >= static_cast<unsigned>(width) || y >= static_cast<unsigned>(height)) return 0;
      return cells[static_cast<std::size_t>(y) * width + x];
    }
  };
  struct Cell {
    int x, y;
  };
  struct Candidate {
    int rotation, dx, dy;
    int sum;
  };

  int score(const std::vector<Cell>& cells, int level, int dx, int dy) const;
  void descend(const std::vector<std::vector<Cell>>& rotations,
               const std::vector<Candidate>& candidates, int level, int window,
               Candidate& best, std::int64_t& evaluations) const;

  double resolution_;
  std::vector<Level> levels_;
};

}  // namespace slam
