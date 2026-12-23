#include "core/consistency.hpp"

#include <algorithm>

namespace slam {

namespace {

struct Visit {
  int submap, node;
};

// Late visits to early submaps, by nodes that the back end did not use. An even
// selection over the whole run.
std::vector<Visit> lateVisits(const Slam& slam, double radius, int most, int minNodesBetween) {
  const int every = slam.options().loopEveryNthNode;
  const auto& nodes = slam.nodes();
  std::vector<Visit> all;
  if (every < 2) return all;
  for (int s = 0; s < static_cast<int>(slam.submaps().size()); ++s) {
    const Submap& submap = slam.submaps()[s];
    const Vec2 middle = nodes[submap.anchor()].global.translation();
    for (int n = 1; n < static_cast<int>(nodes.size()); n += every) {
      if (n > submap.firstNode - minNodesBetween && n < submap.lastNode + minNodesBetween) continue;
      if ((nodes[n].global.translation() - middle).norm() <= radius) all.push_back({s, n});
    }
  }
  const std::size_t stride = std::max<std::size_t>(1, all.size() / std::max(1, most));
  std::vector<Visit> out;
  for (std::size_t k = 0; k < all.size(); k += stride) out.push_back(all[k]);
  return out;
}

}  // namespace

std::vector<Conflict> checkConflicts(const Slam& slam, int maxChecks, int minNodesBetween,
                                     double radius) {
  std::vector<Conflict> out;
  for (const Visit& visit : lateVisits(slam, radius, maxChecks, minNodesBetween)) {
    const Submap& submap = slam.submaps()[visit.submap];
    const Node& node = slam.nodes()[visit.node];
    out.push_back({visit.submap, visit.node,
                   contradiction(submap.grid, node.points, submap.global.between(node.global))});
  }
  return out;
}

std::vector<RevisitCheck> checkRevisits(const Slam& slam, int maxChecks, int minNodesBetween) {
  const SlamOptions& options = slam.options();
  std::vector<RevisitCheck> out;
  LoopSearchOptions search;
  search.linearWindow = 2.0;
  search.angularWindow = 0.3;
  search.minScore = options.loopSearch.minScore;
  int prepared = -1;
  std::optional<LoopMatcher> matcher;
  for (const Visit& visit : lateVisits(slam, 5.0, maxChecks, minNodesBetween)) {
    RevisitCheck check{visit.submap, visit.node, 0.0, 0.0};
    const Submap& submap = slam.submaps()[check.submap];
    const Node& node = slam.nodes()[check.node];
    if (prepared != check.submap) {
      matcher.emplace(submap.grid);
      prepared = check.submap;
    }
    const Pose2 predicted = submap.global.between(node.global);
    const auto found = matcher->match(node.points, predicted, search);
    if (!found) continue;
    ScanMatchOptions fine;
    fine.translationWeight = fine.rotationWeight = 0.5;
    const ScanMatch match = matchScan(submap.grid, node.points, found->pose, fine);
    if (match.score < options.loopRefinedScore ||
        contradiction(submap.grid, node.points, match.pose) > options.maxContradiction)
      continue;
    check.errorGlobal = (match.pose.translation() - predicted.translation()).norm();
    check.errorLocal =
        (match.pose.translation() - submap.local.between(node.local).translation()).norm();
    out.push_back(check);
  }
  return out;
}

}  // namespace slam
