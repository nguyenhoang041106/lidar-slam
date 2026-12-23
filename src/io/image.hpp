// Writes maps and trajectories as PNG images.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "core/occupancy_grid.hpp"

namespace slam {

struct Color {
  std::uint8_t r = 0, g = 0, b = 0;
};

class Image {
 public:
  Image(int width, int height, Color fill = {255, 255, 255});
  // Dark walls on white, unknown space grey. The top of the image is +y.
  static Image fromGrid(const OccupancyGrid& grid);

  int width() const { return width_; }
  int height() const { return height_; }
  void set(int x, int y, Color color);
  // Draws a line through map coordinates; needs an image made by fromGrid.
  void trace(const std::vector<Pose2>& poses, Color color);
  void writePng(const std::string& path) const;

 private:
  int width_, height_;
  std::vector<std::uint8_t> pixels_;
  double resolution_ = 1.0;
  int minX_ = 0, minY_ = 0;
};

}  // namespace slam
