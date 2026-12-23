// Reads and writes 2D pose graphs in the g2o text format.
#pragma once

#include <iosfwd>
#include <string>
#include <vector>

#include "core/pose_graph.hpp"

namespace slam {

struct PoseGraph {
  std::vector<int> ids;  // the ids used in the file, in the order of `poses`
  std::vector<Pose2> poses;
  std::vector<PoseEdge> edges;
  bool hasStartingPoses = true;  // false if the file listed edges only
};

// Returns false and sets `error` if the text is not a valid 2D graph. Records of
// other types are skipped.
bool readG2o(std::istream& in, PoseGraph& graph, std::string& error);
void writeG2o(std::ostream& out, const PoseGraph& graph);

}  // namespace slam
