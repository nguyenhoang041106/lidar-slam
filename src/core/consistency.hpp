// Checks a finished run without knowing the truth.
//
// Takes scans that the back end never used, picks places that were visited again
// much later, and measures directly how the late scan lies on the early submap. A
// good trajectory predicts those measurements. It does not prove that the map is
// free of errors, only that places seen twice fall on top of each other.
#pragma once

#include <vector>

#include "core/slam.hpp"

namespace slam {

struct RevisitCheck {
  int submap = 0, node = 0;
  double errorGlobal = 0.0;  // metres between measured and predicted, with loop closure
  double errorLocal = 0.0;   // the same for the front end alone
};

// `minNodesBetween` sets how much later a visit has to be, in nodes.
std::vector<RevisitCheck> checkRevisits(const Slam& slam, int maxChecks = 400,
                                        int minNodesBetween = 200);

}  // namespace slam
