// Checks a finished run without knowing the truth.
//
// The first check takes scans that the back end never used, picks places that were visited again
// much later, and measures directly how the late scan lies on the early submap. A
// good trajectory predicts those measurements. It does not prove that the map is
// free of errors: a place that was put down metres away from where it was seen before is
// not recognised as the same place, and so not measured.
//
// The second check catches that. It lays late scans on early submaps where the map says
// they belong, and counts the beams that cannot be true, because they cross a wall or
// end on open floor.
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

struct Conflict {
  int submap = 0, node = 0;
  double share = 0.0;  // of the beams, 0 to 1
};

// The same choice of visits, within `radius` metres of the submap's middle.
std::vector<Conflict> checkConflicts(const Slam& slam, int maxChecks = 4000,
                                     int minNodesBetween = 200, double radius = 12.0);

}  // namespace slam
