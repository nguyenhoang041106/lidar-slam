#include "core/slam.hpp"

#include <algorithm>
#include <chrono>
#include <limits>
#include <queue>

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
  options.loopSearch.linearWindow = 12.0;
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
    if (found > 0 && (due || loops_.back().shift > options_.farShift)) optimize();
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
    double doubt = 1.0;
    if (options_.scanMatching) {
      const Pose2 pose = reference.local.between(pose_);
      match = matchInformation(reference.grid, nodes_[index].points, pose);
      // A scan that contradicts the map may have slipped, or the scanner may be tilted, so
      // give the step some slack. The back end can then put an error where it probably
      // arose, instead of bending the whole way.
      if (contradiction(reference.grid, nodes_[index].points, pose) > options_.doubtfulStep)
        doubt = options_.doubt;
    }
    edge.information =
        blurred(match, hintedTranslation_ ? options_.hintSigma : options_.coastingSigma,
                doubt * options_.stepSigmaTranslation, doubt * options_.stepSigmaRotation);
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

// Neighbours in time are tied together already.
bool Slam::tiedInTime(const Submap& submap, int node) const {
  const int margin = options_.nodesPerSubmap / 2;
  return node > submap.firstNode - margin && node < submap.lastNode + margin;
}

void Slam::queueSearch(int submap, int node) {
  if (!options_.loopClosure) return;
  const Submap& s = submaps_[submap];
  if (tiedInTime(s, node)) return;
  const Vec2 middle = nodes_[s.anchor()].global.translation();
  if ((nodes_[node].global.translation() - middle).norm() > options_.maxLoopDistance) return;
  pending_.push_back({submap, node, false, false});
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

double Slam::pathBetween(int submap, int node) {
  if (reach_.size() < submaps_.size()) reach_.resize(submaps_.size());
  Reach& reach = reach_[submap];
  const auto step = [&](int n) {
    return static_cast<float>(nodes_[n].travelled - nodes_[n - 1].travelled);
  };
  const int count = static_cast<int>(nodes_.size());
  // Loops found since the last optimisation have not moved the nodes yet.
  const std::size_t usable = static_cast<std::size_t>(loopsAtLastOptimize_);
  if (reach.metres.empty() || reach.loops != usable) {
    // Dijkstra over the track (n to n+1) and the loops, which count as no distance.
    std::vector<std::vector<int>> across(count);
    for (std::size_t k = 0; k < usable; ++k) {
      if (loops_[k].outlier) continue;
      across[loopEdges_[k].from].push_back(loopEdges_[k].to);
      across[loopEdges_[k].to].push_back(loopEdges_[k].from);
    }
    reach.loops = usable;
    reach.metres.assign(count, std::numeric_limits<float>::max());
    using Entry = std::pair<float, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    const auto visit = [&](int n, float metres) {
      if (metres >= reach.metres[n]) return;
      reach.metres[n] = metres;
      queue.push({metres, n});
    };
    visit(submaps_[submap].anchor(), 0.0f);
    while (!queue.empty()) {
      const auto [metres, n] = queue.top();
      queue.pop();
      if (metres > reach.metres[n]) continue;
      if (n > 0) visit(n - 1, metres + step(n));
      if (n + 1 < count) visit(n + 1, metres + step(n + 1));
      for (int other : across[n]) visit(other, metres);
    }
  }
  for (int n = static_cast<int>(reach.metres.size()); n < count; ++n)
    reach.metres.push_back(reach.metres.back() + step(n));
  return reach.metres[node];
}

void Slam::runSearch() {
  const auto start = std::chrono::steady_clock::now();
  const Search search = pending_.front();
  pending_.pop_front();
  if (linked_.contains({search.submap, search.node})) return;
  const Submap& submap = submaps_[search.submap];
  const Node& node = nodes_[search.node];
  const Pose2 guess = submap.global.between(node.global);

  // The search has to cover the drift between the two places, which grows with the
  // length of track that ties them together. A loop close by makes that short, and
  // then a small window will do, which is many times faster.
  const double open = pathBetween(search.submap, search.node);
  LoopSearchOptions window = options_.loopSearch;
  if (!search.wide) {
    window.linearWindow =
        std::min(window.linearWindow, 2.0 + options_.driftPerMetre * open);
    window.angularWindow =
        std::min(window.angularWindow, 0.1 + options_.turnDriftPerMetre * open);
    // Large windows are slow, so they are for one node in three. If one of them finds a
    // loop, a small window will do for the others, which come back later.
    const bool chosen = (search.node / options_.loopEveryNthNode) % 3 == 0;
    if (window.linearWindow > options_.largeWindow && !chosen) {
      if (!search.deferred) pending_.push_back({search.submap, search.node, false, true});
      return;
    }
  } else {
    window.angularWindow = std::min(window.angularWindow, 0.25);
  }

  ++stats_.loopSearches;
  ++searchesSinceOptimize_;
  const auto found = matcherFor(search.submap).match(node.points, guess, window);
  if (found) {
    stats_.loopEvaluations += found->evaluations;
    ScanMatchOptions fine;
    fine.translationWeight = fine.rotationWeight = 0.5;
    const ScanMatch match = matchScan(submap.grid, node.points, found->pose, fine);
    const double shift = (match.pose.translation() - guess.translation()).norm();
    if (match.score >= options_.loopRefinedScore) {
      const LoopEdge loop{search.submap, search.node, match.pose, match.score, shift, false};
      const double against = contradiction(submap.grid, node.points, match.pose);
      if (against <= (shift > options_.farShift ? options_.maxContradictionFar
                                                : options_.maxContradiction))
        addLoop(loop);
      else if (std::vector<LoopEdge> backers;
               against <= options_.maxContradiction && backedByNeighbours(loop, backers)) {
        for (const LoopEdge& backer : backers) addLoop(backer);
        addLoop(loop);
      }
    }
  }
  stats_.loopSeconds += secondsSince(start);
}

void Slam::addLoop(const LoopEdge& loop) {
  if (!linked_.insert({loop.submap, loop.node}).second) return;
  const Submap& submap = submaps_[loop.submap];
  PoseEdge edge;
  edge.from = submap.anchor();
  edge.to = loop.node;
  edge.measured = nodes_[edge.from].local.between(submap.local * loop.measured);
  // Where the match leaves a direction open, allow two metres.
  edge.information =
      blurred(matchInformation(submap.grid, nodes_[loop.node].points, loop.measured), 2.0,
              options_.loopSigmaTranslation, options_.loopSigmaRotation);
  edge.robustScale = options_.loopRobustScale;
  loopEdges_.push_back(edge);
  loops_.push_back(loop);
}

bool Slam::backedByNeighbours(const LoopEdge& loop, std::vector<LoopEdge>& backers) const {
  const Submap& submap = submaps_[loop.submap];
  // The move the loop asks for, applied to scans taken shortly before and after.
  const Pose2 move = submap.global * loop.measured * nodes_[loop.node].global.inverse();
  double first = nodes_[loop.node].travelled, last = first;
  int against = 0;
  for (int k = -options_.neighbours; k <= options_.neighbours; ++k) {
    const int n = loop.node + 2 * k * options_.loopEveryNthNode;
    if (k == 0 || n < 0 || n >= static_cast<int>(nodes_.size())) continue;
    const Pose2 believed = submap.global.between(nodes_[n].global);
    const Pose2 expected = submap.global.between(move * nodes_[n].global);
    ScanMatchOptions fine = options_.matching;
    fine.translationWeight = fine.rotationWeight = 0.5;
    const ScanMatch match = matchScan(submap.grid, nodes_[n].points, expected, fine);
    const double off = (match.pose.translation() - expected.translation()).norm();
    const double share = contradiction(submap.grid, nodes_[n].points, match.pose);
    if (share > options_.suspectContradiction) {
      ++against;
    } else if (match.score >= options_.loopRefinedScore && share <= options_.maxContradiction &&
               off < 0.5) {
      const double shift = (match.pose.translation() - believed.translation()).norm();
      backers.push_back({loop.submap, n, match.pose, match.score, shift, false});
      first = std::min(first, nodes_[n].travelled);
      last = std::max(last, nodes_[n].travelled);
    }
  }
  const int inFavour = static_cast<int>(backers.size());
  return inFavour >= options_.minBackers && last - first >= options_.backerSpread &&
         against * options_.backersPerOpponent <= inFavour;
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
  bool moved = false;
  for (int k = 0; k < searches && !pending_.empty() && !moved; ++k) {
    const std::size_t before = loops_.size();
    runSearch();
    moved = loops_.size() > before && loops_.back().shift > options_.farShift;
  }
  const bool done = pending_.empty();
  const bool due = searchesSinceOptimize_ >= 200 &&
                   static_cast<int>(loops_.size()) > loopsAtLastOptimize_;
  if (!loops_.empty() && (done || due || moved)) optimize();
  return done && !queueSuspects();
}

bool Slam::queueSuspects() {
  // A place that was put down in the wrong spot by more than the search window looks
  // like any other gap between loops. Its scans give it away: they see through walls of
  // the submap that is there already.
  if (!options_.loopClosure || reviews_ >= options_.maxReviews) return false;
  if (reviews_ > 0 && static_cast<int>(loops_.size()) == loopsAtLastReview_) return false;
  ++reviews_;
  loopsAtLastReview_ = static_cast<int>(loops_.size());
  for (int s = 0; s < static_cast<int>(submaps_.size()); ++s) {
    const Submap& submap = submaps_[s];
    const Vec2 middle = nodes_[submap.anchor()].global.translation();
    for (int n = 0; n < static_cast<int>(nodes_.size()); n += 3 * options_.loopEveryNthNode) {
      if (tiedInTime(submap, n) || linked_.contains({s, n})) continue;
      if ((nodes_[n].global.translation() - middle).norm() > options_.maxLoopDistance) continue;
      const Pose2 pose = submap.global.between(nodes_[n].global);
      if (scanScore(submap.grid, nodes_[n].points, pose) < options_.suspectScore &&
          contradiction(submap.grid, nodes_[n].points, pose) > options_.suspectContradiction)
        pending_.push_back({s, n, true, false});
    }
  }
  return !pending_.empty();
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
