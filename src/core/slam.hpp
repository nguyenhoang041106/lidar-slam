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
#include <set>
#include <utility>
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
  ScanMatchOptions matching{.turnWindow = 0.075};
  int matchPoints = 150;
  double matchCell = 0.5;
  double matchRange = 30.0;
  double speedSeconds = 0.3;  // averaging time of the speed used as a guess

  // A scan becomes a node of the graph after this much motion or time.
  double nodeDistance = 0.2;
  double nodeAngle = 0.35;
  double nodeSeconds = 5.0;
  int nodesPerSubmap = 80;  // each submap overlaps the next by half

  // Back end.
  LoopSearchOptions loopSearch;
  int loopPoints = 180;
  double driftPerMetre = 0.05, turnDriftPerMetre = 0.004;  // widens the search
  double largeWindow = 4.0;        // metres
  double maxLoopDistance = 15.0;  // between a node and the middle of a submap
  int loopEveryNthNode = 3;
  int loopSearchesPerScan = 1;    // spreads the work out over time
  double loopRefinedScore = 0.6;  // needed after fine matching
  // How much of the scan may disagree with the old map; see contradiction() in
  // scan_matcher.hpp. A match that wants to move the robot far needs clear evidence.
  double maxContradiction = 0.08;
  double maxContradictionFar = 0.08;
  double farShift = 0.5;  // metres
  // Between those two limits, scans taken shortly before and after decide: moved in the
  // same way, most of them have to fit as well. One room can look like another, but the
  // way in and out of it seldom does.
  int neighbours = 8;  // asked on each side
  int minBackers = 4, backersPerOpponent = 3;
  double backerSpread = 6.0;  // metres of track
  // At the end of a run, scans that contradict an older map of the same place by more
  // than this share are searched for once more, in the largest window. Each round can
  // bring other places close enough to be found in the next.
  double suspectContradiction = 0.35, suspectScore = 0.45;
  int maxReviews = 4;
  int optimizeEveryNodes = 15;

  // Standard deviations, in metres and radians. The step values say how far the
  // front end may drift from one node to the next, even when the scan fits well.
  double stepSigmaTranslation = 0.01, stepSigmaRotation = 0.0015;
  // A step whose scan contradicts the map this much is trusted this many times less.
  double doubtfulStep = 0.40;
  double doubt = 10.0;
  double loopSigmaTranslation = 0.05, loopSigmaRotation = 0.01;
  double loopRobustScale = 3.0;
  // Trust in the motion guess per step, where the scan leaves the pose open.
  double hintSigma = 0.03;      // metres, with a measured translation
  double coastingSigma = 0.3;   // metres, when assuming that the last motion goes on

  // For a scanner carried through a large building with nothing counting the steps.
  static SlamOptions forRecordings();
};

// What is known about the motion since the previous scan, from wheels or a gyro.
// Anything missing is filled in by assuming the last motion goes on.
struct MotionHint {
  std::optional<Vec2> translation;  // in the previous robot frame
  std::optional<double> rotation;
};

struct Node {
  double time = 0.0;
  double travelled = 0.0;  // metres since the start, by the front end
  Pose2 local, global;
  Scan scan;          // thinned, for drawing the final map
  PointCloud points;  // thinned further, for loop search
};

// A piece of map drawn from consecutive scans. It is treated as rigid and moves with
// its anchor, the node in its middle.
struct Submap {
  Pose2 local, global;
  OccupancyGrid grid;
  int firstNode = 0, lastNode = 0;
  int anchor() const { return (firstNode + lastNode) / 2; }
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
  std::int64_t loopEvaluations = 0;  // poses scored in searches that found something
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
  // The same in small portions. Returns true once there is nothing left to do.
  bool finishSome(int searches);

  Pose2 pose() const;       // best global estimate of where the robot is now
  Pose2 localPose() const { return pose_; }

  const std::vector<Node>& nodes() const { return nodes_; }
  const std::vector<Submap>& submaps() const { return submaps_; }
  const std::vector<LoopEdge>& loops() const { return loops_; }
  const SlamStats& stats() const { return stats_; }
  double lastScore() const { return lastScore_; }
  std::size_t pendingSearches() const { return pending_.size(); }
  // Goes up whenever global poses change, so that a drawn map can be refreshed.
  int revision() const { return stats_.optimizations; }

  // Draws one map from all nodes at their global poses.
  OccupancyGrid renderMap(double resolution = 0.05) const;

  // Settings that may be changed while running.
  SlamOptions& options() { return options_; }
  const SlamOptions& options() const { return options_; }

 private:
  struct Search {
    int submap, node;
    bool wide = false;      // use the largest window
    bool deferred = false;  // came back once already
  };

  Pose2 correction() const;  // local to global, for the present
  void addNode(const Scan& scan);
  void addLoop(const LoopEdge& loop);
  bool backedByNeighbours(const LoopEdge& loop, std::vector<LoopEdge>& backers) const;
  void finishSubmap(int index);
  void queueSearch(int submap, int node);
  void runSearch();
  const LoopMatcher& matcherFor(int submap);
  double pathBetween(int submap, int node);
  bool queueSuspects();
  bool tiedInTime(const Submap& submap, int node) const;
  void optimize();
  void placeSubmaps();

  SlamOptions options_;
  Pose2 pose_;               // local
  Pose2 lastMotion_;
  double lastMotionSeconds_ = 0.0;
  double lastTime_ = 0.0;
  double lastScore_ = 0.0;
  bool hintedTranslation_ = false;
  std::vector<Node> nodes_;
  std::vector<Submap> submaps_;
  std::vector<int> active_;  // one or two submaps still being filled
  std::vector<PoseEdge> stepEdges_, loopEdges_;  // between nodes
  std::vector<LoopEdge> loops_;
  std::deque<Search> pending_;
  std::deque<std::pair<int, std::unique_ptr<LoopMatcher>>> matchers_;  // recently used
  // For each submap, the length of the shortest path of measurements from its anchor to
  // every node, along the track and through loops. Filled when needed.
  struct Reach {
    std::size_t loops = 0;
    std::vector<float> metres;
  };
  std::vector<Reach> reach_;
  std::set<std::pair<int, int>> linked_;  // submap and node of every loop
  int loopsAtLastReview_ = 0;
  int reviews_ = 0;  // rounds of queueSuspects() so far
  int loopsAtLastOptimize_ = 0;
  int nodesAtLastOptimize_ = 0;
  int searchesSinceOptimize_ = 0;
  SlamStats stats_;
};

}  // namespace slam
