// Simultaneous localisation and mapping: scans in, trajectory and map out.
//
// Two parts work together. The front end places each new scan against the most
// recent piece of map (a submap) and is locally accurate, but its small errors add
// up. The back end looks for places seen before, and when it finds one, adjusts
// the whole trajectory so that all the measurements agree as well as they can.
//
// Poses come in two flavours. "Local" poses are what the front end says and never
// change. "Global" poses are the back end's best estimate and move with every
// optimisation.
#pragma once

#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <vector>

#include "core/loop_matcher.hpp"
#include "core/occupancy_grid.hpp"
#include "core/pose_graph.hpp"
#include "core/scan.hpp"
#include "core/scan_matcher.hpp"

namespace slam {

struct SlamOptions {
  bool scanMatching = true;  // off: trust the motion hints alone
  bool loopClosure = true;   // off: front end only

  GridOptions grid;

  // Front end.
  ScanMatchOptions matching;
  int matchPoints = 150;
  double matchCell = 0.5;
  double matchRange = 30.0;

  // A scan becomes a node of the graph after this much motion or time.
  double nodeDistance = 0.2;
  double nodeAngle = 0.35;
  double nodeSeconds = 5.0;
  int nodesPerSubmap = 80;  // each submap overlaps the next by half

  // Back end.
  LoopSearchOptions loopSearch;
  int loopPoints = 180;
  double maxLoopDistance = 15.0;  // between a node and the middle of a submap
  int loopEveryNthNode = 3;
  int loopSearchesPerScan = 1;    // spreads the work out over time
  double loopRefinedScore = 0.6;  // needed after fine matching
  double maxContradiction = 0.08; // see contradiction() in scan_matcher.hpp
  int optimizeEveryNodes = 15;

  // Standard deviations, in metres and radians.
  double nodeSigmaTranslation = 0.05, nodeSigmaRotation = 0.01;
  double loopSigmaTranslation = 0.05, loopSigmaRotation = 0.01;
  double loopRobustScale = 3.0;
};

// What is known about the motion since the previous scan, from wheels or a gyro.
// Anything missing is filled in by assuming the last motion goes on.
struct MotionHint {
  std::optional<Vec2> translation;  // in the previous robot frame
  std::optional<double> rotation;
};

struct Node {
  double time = 0.0;
  Pose2 local, global;
  Scan scan;          // thinned, for drawing the final map
  PointCloud points;  // thinned further, for loop search
};

struct Submap {
  Pose2 local, global;
  OccupancyGrid grid;
  int firstNode = 0, lastNode = 0;
  bool finished = false;
};

struct LoopEdge {
  int submap = 0, node = 0;
  Pose2 measured;         // of the node, in the submap
  double score = 0.0;
  double shift = 0.0;     // metres the match moved the node from where it was believed to be
  bool outlier = false;   // disagrees with the rest after optimisation
};

struct SlamStats {
  std::int64_t scans = 0;
  std::int64_t loopSearches = 0;
  std::int64_t loopEvaluations = 0;
  int optimizations = 0;
  double lastOptimizeSeconds = 0.0;
  double matchSeconds = 0.0, loopSeconds = 0.0, optimizeSeconds = 0.0;
};

class Slam {
 public:
  explicit Slam(const SlamOptions& options = {});

  // Takes in the next scan. Returns true if it became a node.
  bool addScan(const Scan& scan, const MotionHint& hint);

  // Works off all pending loop searches and optimises until nothing changes.
  void finish();

  Pose2 pose() const;       // best global estimate of where the robot is now
  Pose2 localPose() const { return pose_; }

  const std::vector<Node>& nodes() const { return nodes_; }
  const std::vector<Submap>& submaps() const { return submaps_; }
  const std::vector<LoopEdge>& loops() const { return loops_; }
  const SlamStats& stats() const { return stats_; }
  std::size_t pendingSearches() const { return pending_.size(); }
  // Goes up whenever global poses change, so that a drawn map can be refreshed.
  int revision() const { return stats_.optimizations; }

  // Draws one map from all nodes at their global poses.
  OccupancyGrid renderMap(double resolution = 0.05) const;

  // Settings that may be changed while running.
  SlamOptions& options() { return options_; }

 private:
  struct Search {
    int submap, node;
  };

  Pose2 correction() const;  // local to global, for the present
  void addNode(const Scan& scan);
  void finishSubmap(int index);
  void queueSearch(int submap, int node);
  void runSearch();
  const LoopMatcher& matcherFor(int submap);
  void optimize();

  SlamOptions options_;
  Pose2 pose_;               // local
  Pose2 lastMotion_;
  double lastMotionSeconds_ = 0.0;
  double lastTime_ = 0.0;
  std::vector<Node> nodes_;
  std::vector<Submap> submaps_;
  std::vector<int> active_;  // one or two submaps still being filled
  std::vector<PoseEdge> nodeEdges_, loopEdges_;  // submap index in `from`, node in `to`
  std::vector<LoopEdge> loops_;
  std::deque<Search> pending_;
  std::deque<std::pair<int, std::unique_ptr<LoopMatcher>>> matchers_;  // recently used
  int loopsAtLastOptimize_ = 0;
  int nodesAtLastOptimize_ = 0;
  SlamStats stats_;
};

}  // namespace slam
