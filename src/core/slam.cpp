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

// What a match says about the pose, given that something else fixes the pose to
// within `openSigma` even where the scan says nothing, and blurred by errors of the
// map itself, which the match cannot see.
Information blurred(Information match, double openSigma, double sigmaTranslation,
                    double sigmaRotation) {
  match[0] += 1.0 / (openSigma * openSigma);
  match[4] += 1.0 / (openSigma * openSigma);
  match[8] += 1.0;
  Information covariance = invert(match);
  covariance[0] += sigmaTranslation * sigmaTranslation;
  covariance[4] += sigmaTranslation * sigmaTranslation;
  covariance[8] += sigmaRotation * sigmaRotation;
  return invert(covariance);
}

}  // namespace

SlamOptions SlamOptions::forRecordings() {
  // The guess for each scan is poorer than on wheels, and the building is larger.
  SlamOptions options;
  options.matchPoints = 200;
  options.nodesPerSubmap = 120;
  options.maxLoopDistance = 20.0;
  options.loopSearchesPerScan = 2;
  // People walk past and doors move, so more beams may disagree with the old map.
  options.maxContradiction = 0.25;
  return options;
}

Slam::Slam(const SlamOptions& options) : options_(options) {}

Pose2 Slam::correction() const {
  if (nodes_.empty()) return {};
  return nodes_.back().global * nodes_.back().local.inverse();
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
  hintedTranslation_ = hint.translation.has_value();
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
    lastScore_ = match.score;
  }
  if (dt > 0.0) {
    // Single steps are noisy, so the speed is averaged over a short while.
    const Pose2 step = before.between(pose_);
    const double share =
        lastMotionSeconds_ > 0.0 ? 1.0 - std::exp(-dt / options_.speedSeconds) : 1.0;
    const double k = lastMotionSeconds_ > 0.0 ? dt / lastMotionSeconds_ : 0.0;
    const Vec2 carried{lastMotion_.x * k, lastMotion_.y * k};
    lastMotion_ = {carried.x + share * (step.x - carried.x),
                   carried.y + share * (step.y - carried.y),
                   lastMotion_.theta * k + share * (step.theta - lastMotion_.theta * k)};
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
  if (index > 0)
    node.travelled = nodes_.back().travelled +
                     (pose_.translation() - nodes_.back().local.translation()).norm();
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
  }
  if (index > 0) {
    // The measured step from the node before. Along a bare corridor the match leaves
    // one direction open, and only the motion guess holds it.
    const Submap& reference = submaps_[active_.front()];
    PoseEdge edge;
    edge.from = index - 1;
    edge.to = index;
    edge.measured = nodes_[index - 1].local.between(pose_);
    Information match{};
    if (options_.scanMatching)
      match = matchInformation(reference.grid, nodes_[index].points,
                               reference.local.between(pose_));
    edge.information =
        blurred(match, hintedTranslation_ ? options_.hintSigma : options_.coastingSigma,
                options_.stepSigmaTranslation, options_.stepSigmaRotation);
    stepEdges_.push_back(edge);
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
  const Vec2 middle = nodes_[s.anchor()].global.translation();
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

  // The search has to cover the drift since the last loop. Right after one, a small
  // window will do, which is many times faster.
  const int later = std::max(search.node, submap.anchor());
  const double open = std::max(0.0, nodes_[later].travelled - closedUpTo_);
  LoopSearchOptions window = options_.loopSearch;
  window.linearWindow = std::min(window.linearWindow, 2.0 + options_.driftPerMetre * open);
  window.angularWindow =
      std::min(window.angularWindow, 0.1 + options_.turnDriftPerMetre * open);

  ++stats_.loopSearches;
  ++searchesSinceOptimize_;
  const auto found = matcherFor(search.submap).match(node.points, guess, window);
  if (found) {
    stats_.loopEvaluations += found->evaluations;
    ScanMatchOptions fine;
    fine.translationWeight = fine.rotationWeight = 0.5;
    const ScanMatch match = matchScan(submap.grid, node.points, found->pose, fine);
    const double shift = (match.pose.translation() - guess.translation()).norm();
    const double limit =
        shift > options_.farShift ? options_.maxContradictionFar : options_.maxContradiction;
    if (match.score >= options_.loopRefinedScore &&
        contradiction(submap.grid, node.points, match.pose) <= limit) {
      // Where the match leaves a direction open, allow two metres.
      PoseEdge edge;
      edge.from = submap.anchor();
      edge.to = search.node;
      edge.measured = nodes_[edge.from].local.between(submap.local * match.pose);
      edge.information = blurred(matchInformation(submap.grid, node.points, match.pose), 2.0,
                                 options_.loopSigmaTranslation, options_.loopSigmaRotation);
      edge.robustScale = options_.loopRobustScale;
      loopEdges_.push_back(edge);
      closedUpTo_ = std::max(closedUpTo_, nodes_[later].travelled);
      loops_.push_back(
          {search.submap, search.node, match.pose, match.score, shift, false});
    }
  }
  stats_.loopSeconds += secondsSince(start);
}

void Slam::optimize() {
  const auto start = std::chrono::steady_clock::now();
  std::vector<Pose2> poses;
  poses.reserve(nodes_.size());
  for (const Node& n : nodes_) poses.push_back(n.global);
  std::vector<PoseEdge> edges = stepEdges_;
  edges.insert(edges.end(), loopEdges_.begin(), loopEdges_.end());

  // After a long drift even a true loop looks like an outlier at first. So start
  // tolerant and tighten: true loops pull the map together, and those that still
  // disagree afterwards lose their say.
  OptimizeOptions solver;
  solver.maxIterations = 10;
  solver.relativeTolerance = 1e-4;
  for (double tolerance : {16.0, 4.0, 1.0}) {
    for (std::size_t k = stepEdges_.size(); k < edges.size(); ++k)
      edges[k].robustScale = options_.loopRobustScale * tolerance;
    optimizePoses(poses, edges, {}, solver);
  }
  for (std::size_t n = 0; n < nodes_.size(); ++n) nodes_[n].global = poses[n];
  placeSubmaps();

  const double limit = options_.loopRobustScale * options_.loopRobustScale * 4.0;
  for (std::size_t k = 0; k < loops_.size(); ++k) {
    const PoseEdge& edge = loopEdges_[k];
    loops_[k].outlier =
        edgeChiSquared(nodes_[edge.from].global, nodes_[edge.to].global, edge) > limit;
  }
  loopsAtLastOptimize_ = static_cast<int>(loops_.size());
  nodesAtLastOptimize_ = static_cast<int>(nodes_.size());
  searchesSinceOptimize_ = 0;
  ++stats_.optimizations;
  stats_.lastOptimizeSeconds = secondsSince(start);
  stats_.optimizeSeconds += stats_.lastOptimizeSeconds;
}

void Slam::placeSubmaps() {
  for (Submap& submap : submaps_) {
    const Node& anchor = nodes_[submap.anchor()];
    submap.global = anchor.global * anchor.local.between(submap.local);
  }
}

void Slam::finish() {
  while (!finishSome(200)) {
  }
}

bool Slam::finishSome(int searches) {
  if (nodes_.empty()) return true;
  for (int s : active_) finishSubmap(s);
  active_.clear();
  for (int k = 0; k < searches && !pending_.empty(); ++k) runSearch();
  const bool done = pending_.empty();
  const bool due = searchesSinceOptimize_ >= 200 &&
                   static_cast<int>(loops_.size()) > loopsAtLastOptimize_;
  if (!loops_.empty() && (done || due)) optimize();
  return done;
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
