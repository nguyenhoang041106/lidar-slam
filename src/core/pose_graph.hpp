// Pose graph optimisation in the plane.
//
// The unknowns are poses. Each edge is a measurement of one pose seen from
// another. The optimiser looks for the poses that disagree least with all the
// measurements together, weighting each by how certain it is.
#pragma once

#include <array>
#include <vector>

#include "core/geometry.hpp"

namespace slam {

// Symmetric 3x3 matrix over (x, y, theta), row major.
using Information = std::array<double, 9>;

// Information (inverse covariance) of a measurement with independent errors.
Information informationFromSigmas(double sigmaTranslation, double sigmaRotation);

struct PoseEdge {
  int from = 0;
  int to = 0;
  Pose2 measured;  // pose of `to` as seen from `from`
  Information information{};
  // If positive, errors larger than about this many standard deviations are
  // discounted (Cauchy loss), so that a wrong loop closure cannot bend the map.
  double robustScale = 0.0;
};

struct OptimizeOptions {
  int maxIterations = 100;
  double relativeTolerance = 1e-9;  // stop when the cost falls by less than this share
};

struct OptimizeReport {
  double initialCost = 0.0;
  double finalCost = 0.0;
  int iterations = 0;
  bool converged = false;
};

// Error of one edge: (x, y) in the frame of `to` as measured, and heading.
std::array<double, 3> edgeError(const Pose2& from, const Pose2& to, const Pose2& measured);

// Squared error of one edge in units of its uncertainty, before any robust loss.
double edgeChiSquared(const Pose2& from, const Pose2& to, const PoseEdge& edge);

// Sum over all edges, including robust losses.
double totalCost(const std::vector<Pose2>& poses, const std::vector<PoseEdge>& edges);

// Levenberg-Marquardt. `fixed[i]` holds pose i still; at least one pose in every
// connected part of the graph has to be fixed. Pass an empty vector to fix pose 0.
OptimizeReport optimizePoses(std::vector<Pose2>& poses, const std::vector<PoseEdge>& edges,
                             const std::vector<char>& fixed = {},
                             const OptimizeOptions& options = {});

// Replaces all poses by an estimate that needs no starting guess: first the
// headings from a linear problem in cos and sin, then the positions given those
// headings. Pose 0 keeps its value. Returns false if the graph is not connected.
bool initializePoses(std::vector<Pose2>& poses, const std::vector<PoseEdge>& edges);

}  // namespace slam
