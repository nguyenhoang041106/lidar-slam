#include "core/consistency.hpp"

#include <algorithm>

namespace slam {

std::vector<RevisitCheck> checkRevisits(const Slam& slam, int maxChecks, int minNodesBetween) {
  const SlamOptions& options = slam.options();
  const auto& nodes = slam.nodes();
  const auto& submaps = slam.submaps();
  std::vector<RevisitCheck> pairs;
  for (int s = 0; s < static_cast<int>(submaps.size()); ++s) {
    const Vec2 middle =
        nodes[(submaps[s].firstNode + submaps[s].lastNode) / 2].global.translation();
    for (int n = 0; n < static_cast<int>(nodes.size()); ++n) {
      if (options.loopEveryNthNode < 2 || n % options.loopEveryNthNode != 1) continue;  // unused
      if (n > submaps[s].firstNode - minNodesBetween && n < submaps[s].lastNode + minNodesBetween)
        continue;
      if ((nodes[n].global.translation() - middle).norm() > 5.0) continue;
      pairs.push_back({s, n, 0, 0});
    }
  }
  // An even selection over the whole run.
  const std::size_t stride = std::max<std::size_t>(1, pairs.size() / std::max(1, maxChecks));
  std::vector<RevisitCheck> out;
  LoopSearchOptions search;
  search.linearWindow = 2.0;
  search.angularWindow = 0.3;
  search.minScore = options.loopSearch.minScore;
  int prepared = -1;
  std::optional<LoopMatcher> matcher;
  for (std::size_t k = 0; k < pairs.size(); k += stride) {
    RevisitCheck check = pairs[k];
    const Submap& submap = submaps[check.submap];
    const Node& node = nodes[check.node];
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
