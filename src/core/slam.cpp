#include "core/slam.hpp"

#include <algorithm>
#include <chrono>

namespace slam {
namespace {

constexpr std::size_t kMatchersKept = 12;

double secondsSince(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// Inverse of a symmetric positive definite 3x3 matrix.
Information invert(const Information& m) {
  const double c00 = m[4] * m[8] - m[5] * m[7], c01 = m[5] * m[6] - m[3] * m[8],
               c02 = m[3] * m[7] - m[4] * m[6];
  const double det = m[0] * c00 + m[1] * c01 + m[2] * c02;
  Information out{c00, m[2] * m[7] - m[1] * m[8], m[1] * m[5] - m[2] * m[4],
                  c01, m[0] * m[8] - m[2] * m[6], m[2] * m[3] - m[0] * m[5],
                  c02, m[1] * m[6] - m[0] * m[7], m[0] * m[4] - m[1] * m[3]};
  for (double& v : out) v /= det;
  return out;
}

// What the match says about the pose, blurred by the errors inside a submap, which
// no single match can see.
Information loopInformation(Information match, double sigmaTranslation, double sigmaRotation) {
  // Where the scan says nothing, allow the pose to be off by about two metres.
  match[0] += 0.25;
  match[4] += 0.25;
  match[8] += 0.25;
  Information covariance = invert(match);
  covariance[0] += sigmaTranslation * sigmaTranslation;
  covariance[4] += sigmaTranslation * sigmaTranslation;
  covariance[8] += sigmaRotation * sigmaRotation;
  return invert(covariance);
}

}  // namespace

Slam::Slam(const SlamOptions& options) : options_(options) {}

Pose2 Slam::correction() const {
  if (submaps_.empty()) return {};
  const Submap& s = submaps_[active_.empty() ? submaps_.size() - 1 : active_.front()];
  return s.global * s.local.inverse();
}

Pose2 Slam::pose() const { return correction() * pose_; }

bool Slam::addScan(const Scan& scan, const MotionHint& hint) {
  const auto start = std::chrono::steady_clock::now();
  const double dt = stats_.scans > 0 ? scan.time - lastTime_ : 0.0;
  ++stats_.scans;
  lastTime_ = scan.time;

  // Guess: the hint where there is one, otherwise more of the last motion.
  Pose2 motion;
  if (lastMotionSeconds_ > 0.0) {
    const double k = dt / lastMotionSeconds_;
    motion = {lastMotion_.x * k, lastMotion_.y * k, lastMotion_.theta * k};
  }
  if (hint.translation) {
    motion.x = hint.translation->x;
    motion.y = hint.translation->y;
  }
  if (hint.rotation) motion.theta = *hint.rotation;
  const Pose2 before = pose_;
  pose_ = pose_ * motion;

  if (options_.scanMatching && !active_.empty()) {
    const PointCloud points = adaptiveFilter(scan.hits, options_.matchPoints, options_.matchCell,
                                             options_.matchRange);
    const Submap& submap = submaps_[active_.front()];
    const ScanMatch match =
        matchScan(submap.grid, points, submap.local.between(pose_), options_.matching);
    if (!points.empty()) pose_ = submap.local * match.pose;
  }
  if (dt > 0.0) {
    lastMotion_ = before.between(pose_);
    lastMotionSeconds_ = dt;
  }
  stats_.matchSeconds += secondsSince(start);

  bool isNode = nodes_.empty();
  if (!isNode) {
    const Pose2 moved = nodes_.back().local.between(pose_);
    isNode = moved.translation().norm() > options_.nodeDistance ||
             std::abs(moved.theta) > options_.nodeAngle ||
             scan.time - nodes_.back().time > options_.nodeSeconds;
  }
  if (isNode) addNode(scan);

  if (options_.loopClosure) {
    for (int k = 0; k < options_.loopSearchesPerScan && !pending_.empty(); ++k) runSearch();
    const int found = static_cast<int>(loops_.size()) - loopsAtLastOptimize_;
    const bool due = static_cast<int>(nodes_.size()) - nodesAtLastOptimize_ >=
                     options_.optimizeEveryNodes;
    if (found > 0 && (due || loops_.back().shift > 0.5)) optimize();
  }
  return isNode;
}

void Slam::addNode(const Scan& scan) {
  const int index = static_cast<int>(nodes_.size());
  Node node;
  node.time = scan.time;
  node.local = pose_;
  node.global = correction() * pose_;
  node.points = adaptiveFilter(scan.hits, options_.loopPoints, 0.9, 30.0);
  node.scan.time = scan.time;
  node.scan.origin = scan.origin;
  node.scan.hits = voxelFilter(scan.hits, options_.grid.resolution);
  node.scan.misses = voxelFilter(scan.misses, options_.grid.resolution);

  // Start a new submap when the newest one is half full.
  const int half = std::max(1, options_.nodesPerSubmap / 2);
  if (active_.empty() || index - submaps_[active_.back()].firstNode >= half) {
    if (active_.size() == 2) {
      finishSubmap(active_.front());
      active_.erase(active_.begin());
    }
    Submap submap{pose_, node.global, OccupancyGrid(options_.grid), index, index, false};
    submaps_.push_back(std::move(submap));
    active_.push_back(static_cast<int>(submaps_.size()) - 1);
  }
  nodes_.push_back(std::move(node));

  for (int s : active_) {
    Submap& submap = submaps_[s];
    const Pose2 relative = submap.local.between(pose_);
    submap.grid.insert(scan, relative);
    submap.lastNode = index;
    PoseEdge edge;
    edge.from = s;
    edge.to = index;
    edge.measured = relative;
    edge.information =
        informationFromSigmas(options_.nodeSigmaTranslation, options_.nodeSigmaRotation);
    nodeEdges_.push_back(edge);
  }

  if (index % options_.loopEveryNthNode == 0)
    for (int s = 0; s < static_cast<int>(submaps_.size()); ++s)
      if (submaps_[s].finished) queueSearch(s, index);
}

void Slam::finishSubmap(int index) {
  submaps_[index].finished = true;
  submaps_[index].grid.crop();
  for (int n = 0; n < submaps_[index].firstNode; n += options_.loopEveryNthNode)
    queueSearch(index, n);
}

void Slam::queueSearch(int submap, int node) {
  if (!options_.loopClosure) return;
  // Neighbours in time are tied together already.
  const Submap& s = submaps_[submap];
  const int margin = options_.nodesPerSubmap / 2;
  if (node > s.firstNode - margin && node < s.lastNode + margin) return;
  const Vec2 middle = nodes_[(s.firstNode + s.lastNode) / 2].global.translation();
  if ((nodes_[node].global.translation() - middle).norm() > options_.maxLoopDistance) return;
  pending_.push_back({submap, node});
}

const LoopMatcher& Slam::matcherFor(int submap) {
  for (std::size_t k = 0; k < matchers_.size(); ++k)
    if (matchers_[k].first == submap) {
      auto entry = std::move(matchers_[k]);
      matchers_.erase(matchers_.begin() + static_cast<std::ptrdiff_t>(k));
      matchers_.push_front(std::move(entry));
      return *matchers_.front().second;
    }
  if (matchers_.size() >= kMatchersKept) matchers_.pop_back();
  matchers_.emplace_front(submap, std::make_unique<LoopMatcher>(submaps_[submap].grid));
  return *matchers_.front().second;
}

void Slam::runSearch() {
  const auto start = std::chrono::steady_clock::now();
  const Search search = pending_.front();
  pending_.pop_front();
  const Submap& submap = submaps_[search.submap];
  const Node& node = nodes_[search.node];
  const Pose2 guess = submap.global.between(node.global);

  ++stats_.loopSearches;
  const auto found = matcherFor(search.submap).match(node.points, guess, options_.loopSearch);
  if (found) {
    stats_.loopEvaluations += found->evaluations;
    ScanMatchOptions fine;
    fine.translationWeight = fine.rotationWeight = 0.5;
    const ScanMatch match = matchScan(submap.grid, node.points, found->pose, fine);
    if (match.score >= options_.loopRefinedScore &&
        contradiction(submap.grid, node.points, match.pose) <= options_.maxContradiction) {
      PoseEdge edge;
      edge.from = search.submap;
      edge.to = search.node;
      edge.measured = match.pose;
      edge.information =
          loopInformation(matchInformation(submap.grid, node.points, match.pose),
                          options_.loopSigmaTranslation, options_.loopSigmaRotation);
      edge.robustScale = options_.loopRobustScale;
      loopEdges_.push_back(edge);
      loops_.push_back({search.submap, search.node, match.pose, match.score,
                        (match.pose.translation() - guess.translation()).norm(), false});
    }
  }
  stats_.loopSeconds += secondsSince(start);
}

void Slam::optimize() {
  const auto start = std::chrono::steady_clock::now();
  const int offset = static_cast<int>(submaps_.size());
  std::vector<Pose2> poses;
  poses.reserve(submaps_.size() + nodes_.size());
  for (const Submap& s : submaps_) poses.push_back(s.global);
  for (const Node& n : nodes_) poses.push_back(n.global);
  std::vector<PoseEdge> edges;
  edges.reserve(nodeEdges_.size() + loopEdges_.size());
  for (const auto* list : {&nodeEdges_, &loopEdges_})
    for (PoseEdge edge : *list) {
      edge.to += offset;
      edges.push_back(edge);
    }
  OptimizeOptions solver;
  solver.maxIterations = 20;
  solver.relativeTolerance = 1e-5;
  optimizePoses(poses, edges, {}, solver);
  for (std::size_t s = 0; s < submaps_.size(); ++s) submaps_[s].global = poses[s];
  for (std::size_t n = 0; n < nodes_.size(); ++n) nodes_[n].global = poses[offset + n];

  const double limit = options_.loopRobustScale * options_.loopRobustScale * 4.0;
  for (std::size_t k = 0; k < loops_.size(); ++k)
    loops_[k].outlier = edgeChiSquared(submaps_[loops_[k].submap].global,
                                       nodes_[loops_[k].node].global, loopEdges_[k]) > limit;

  loopsAtLastOptimize_ = static_cast<int>(loops_.size());
  nodesAtLastOptimize_ = static_cast<int>(nodes_.size());
  ++stats_.optimizations;
  stats_.lastOptimizeSeconds = secondsSince(start);
  stats_.optimizeSeconds += stats_.lastOptimizeSeconds;
}

void Slam::finish() {
  if (nodes_.empty()) return;
  for (int s : active_) finishSubmap(s);
  active_.clear();
  while (!pending_.empty()) {
    for (int k = 0; k < 200 && !pending_.empty(); ++k) runSearch();
    if (static_cast<int>(loops_.size()) > loopsAtLastOptimize_) optimize();
  }
  if (!loops_.empty()) optimize();
}

OccupancyGrid Slam::renderMap(double resolution) const {
  GridOptions grid = options_.grid;
  grid.resolution = resolution;
  OccupancyGrid map(grid);
  for (const Node& node : nodes_) map.insert(node.scan, node.global);
  map.crop();
  return map;
}

}  // namespace slam
