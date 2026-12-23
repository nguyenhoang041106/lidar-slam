// A map made of square cells, each holding the probability that it is occupied.
//
// Probabilities are stored as log-odds in one byte per cell. In log-odds, combining
// an observation with what is already known is an addition, so a scan updates a
// cell by adding a small constant: up if the beam ended there, down if it passed
// through. The grid grows as needed.
#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "core/geometry.hpp"
#include "core/scan.hpp"

namespace slam {

struct GridOptions {
  double resolution = 0.05;  // metres per cell
  double hitProbability = 0.55;
  double missProbability = 0.49;
};

class OccupancyGrid {
 public:
  explicit OccupancyGrid(const GridOptions& options = {});

  // Adds a scan taken with the robot at `pose`. Each cell changes at most once per
  // scan, and a hit wins over a miss.
  void insert(const Scan& scan, const Pose2& pose);

  double resolution() const { return options_.resolution; }
  int width() const { return width_; }
  int height() const { return height_; }
  // Index of the first column and row. Cell (0, 0) starts at the frame's origin.
  int minX() const { return minX_; }
  int minY() const { return minY_; }

  int cellIndex(double coordinate) const {
    return static_cast<int>(std::floor(coordinate * inverseResolution_));
  }

  // Raw byte of a cell: 0 if never observed, otherwise 1 (free) to 255 (occupied).
  std::uint8_t value(int cx, int cy) const {
    const int x = cx - minX_, y = cy - minY_;
    if (x < 0 || y < 0 || x >= width_ || y >= height_) return 0;
    return cells_[static_cast<std::size_t>(y) * width_ + x];
  }
  bool known(int cx, int cy) const { return value(cx, cy) != 0; }
  // Unobserved cells count as almost certainly free when matching scans.
  double probability(int cx, int cy) const { return kProbability[value(cx, cy)]; }

  // Smoothly interpolated probability at a point, with its gradient.
  struct Sample {
    double value, dx, dy;
  };
  Sample interpolate(double x, double y) const;

  // Drops empty rows and columns around the observed area.
  void crop();

  const std::vector<std::uint8_t>& cells() const { return cells_; }

  static const std::array<double, 256> kProbability;

 private:
  void include(int cx, int cy);
  void resize(int minX, int minY, int maxX, int maxY);
  void touch(int cx, int cy, int delta);
  void castRay(const Vec2& from, const Vec2& to);

  GridOptions options_;
  double inverseResolution_;
  int hitStep_, missStep_;
  int minX_ = 0, minY_ = 0, width_ = 0, height_ = 0;
  std::vector<std::uint8_t> cells_;
  std::vector<std::uint8_t> touched_;       // cells already changed by this scan
  std::vector<std::size_t> touchedIndices_;
};

}  // namespace slam
