// The map as currently believed, kept up to date while the robot runs.
//
// New nodes are added as they come. When the back end moves old nodes by more than
// half a cell, the map is redrawn from scratch.
#pragma once

#include "core/slam.hpp"

namespace slam {

class LiveMap {
 public:
  explicit LiveMap(double resolution = 0.1);

  // Returns true if the map was redrawn rather than added to.
  bool update(const Slam& slam);

  const OccupancyGrid& grid() const { return grid_; }

 private:
  GridOptions options_;
  OccupancyGrid grid_;
  std::vector<Pose2> drawn_;  // where each node was when it was drawn
  int revision_ = 0;
};

}  // namespace slam
