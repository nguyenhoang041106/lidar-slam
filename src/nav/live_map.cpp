#include "nav/live_map.hpp"

#include <algorithm>

namespace slam {

LiveMap::LiveMap(double resolution) {
  options_.resolution = resolution;
  // Fewer scans cover each cell than in a submap, so each one counts for more.
  options_.hitProbability = 0.62;
  options_.missProbability = 0.46;
  grid_ = OccupancyGrid(options_);
}

bool LiveMap::update(const Slam& slam) {
  const auto& nodes = slam.nodes();
  bool redraw = false;
  if (slam.revision() != revision_) {
    revision_ = slam.revision();
    for (std::size_t n = 0; n < drawn_.size() && !redraw; ++n) {
      const Pose2 moved = drawn_[n].between(nodes[n].global);
      redraw = moved.translation().norm() > 0.5 * options_.resolution ||
               std::abs(moved.theta) > 0.01;
    }
  }
  if (redraw) {
    grid_ = OccupancyGrid(options_);
    drawn_.clear();
  }
  for (std::size_t n = drawn_.size(); n < nodes.size(); ++n) {
    grid_.insert(nodes[n].scan, nodes[n].global);
    drawn_.push_back(nodes[n].global);
  }
  return redraw;
}

}  // namespace slam
