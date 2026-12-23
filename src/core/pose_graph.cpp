#include "core/pose_graph.hpp"

#include <algorithm>
#include <cmath>

#include "core/block_cholesky.hpp"

namespace slam {
namespace {

using Mat3 = std::array<double, 9>;

// a^T * b
Mat3 transposeTimes(const Mat3& a, const Mat3& b) {
  Mat3 out{};
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      for (int k = 0; k < 3; ++k) out[r * 3 + c] += a[k * 3 + r] * b[k * 3 + c];
  return out;
}

Mat3 times(const Mat3& a, const Mat3& b) {
  Mat3 out{};
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      for (int k = 0; k < 3; ++k) out[r * 3 + c] += a[r * 3 + k] * b[k * 3 + c];
  return out;
}

double quadratic(const Information& w, const std::array<double, 3>& e) {
  double sum = 0.0;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) sum += e[r] * w[r * 3 + c] * e[c];
  return sum;
}

double robustLoss(double chi2, double scale) {
  if (scale <= 0.0) return chi2;
  const double c2 = scale * scale;
  return c2 * std::log1p(chi2 / c2);
}

// Derivative of the loss: how much an edge still counts at this error.
double robustWeight(double chi2, double scale) {
  if (scale <= 0.0) return 1.0;
  return 1.0 / (1.0 + chi2 / (scale * scale));
}

struct Linearized {
  std::array<double, 3> error;
  Mat3 dFrom;  // derivative by (x, y, theta) of `from`
  Mat3 dTo;
};

Linearized linearize(const Pose2& from, const Pose2& to, const Pose2& measured) {
  const double cm = std::cos(measured.theta), sm = std::sin(measured.theta);
  const double cf = std::cos(from.theta), sf = std::sin(from.theta);
  const double dx = to.x - from.x, dy = to.y - from.y;

  // R = Rm^T Rf^T is a rotation by -(from + measured).
  const double c = cf * cm - sf * sm, s = sf * cm + cf * sm;

  Linearized out;
  out.error = edgeError(from, to, measured);
  out.dTo = {c, s, 0, -s, c, 0, 0, 0, 1};
  out.dFrom = {-c, -s, -s * dx + c * dy, s, -c, -c * dx - s * dy, 0, 0, -1};
  return out;
}

std::vector<std::pair<int, int>> freePairs(const std::vector<PoseEdge>& edges,
                                           const std::vector<char>& fixed) {
  std::vector<std::pair<int, int>> pairs;
  pairs.reserve(edges.size());
  for (const auto& e : edges)
    if (!fixed[e.from] && !fixed[e.to] && e.from != e.to) pairs.push_back({e.from, e.to});
  return pairs;
}

}  // namespace

Information informationFromSigmas(double sigmaTranslation, double sigmaRotation) {
  const double t = 1.0 / (sigmaTranslation * sigmaTranslation);
  const double r = 1.0 / (sigmaRotation * sigmaRotation);
  return {t, 0, 0, 0, t, 0, 0, 0, r};
}

std::array<double, 3> edgeError(const Pose2& from, const Pose2& to, const Pose2& measured) {
  const Pose2 e = measured.between(from.between(to));
  return {e.x, e.y, e.theta};
}

double edgeChiSquared(const Pose2& from, const Pose2& to, const PoseEdge& edge) {
  return quadratic(edge.information, edgeError(from, to, edge.measured));
}

double totalCost(const std::vector<Pose2>& poses, const std::vector<PoseEdge>& edges) {
  double sum = 0.0;
  for (const auto& e : edges)
    sum += robustLoss(edgeChiSquared(poses[e.from], poses[e.to], e), e.robustScale);
  return sum;
}

OptimizeReport optimizePoses(std::vector<Pose2>& poses, const std::vector<PoseEdge>& edges,
                             const std::vector<char>& fixedIn, const OptimizeOptions& options) {
  const int n = static_cast<int>(poses.size());
  OptimizeReport report;
  report.initialCost = report.finalCost = totalCost(poses, edges);
  if (n == 0 || edges.empty()) {
    report.converged = true;
    return report;
  }

  std::vector<char> fixed = fixedIn;
  if (fixed.empty()) {
    fixed.assign(n, 0);
    fixed[0] = 1;
  }

  BlockCholesky<3> solver;
  solver.analyze(n, freePairs(edges, fixed));

  std::vector<Mat3> diagonal(n);
  std::vector<Mat3> offDiagonal(edges.size());
  std::vector<double> gradient(3 * n), step(3 * n);
  std::vector<Pose2> candidate(n);
  double cost = report.initialCost;
  double damping = 1e-6;

  while (report.iterations < options.maxIterations && !report.converged) {
    ++report.iterations;

    std::fill(diagonal.begin(), diagonal.end(), Mat3{});
    std::fill(gradient.begin(), gradient.end(), 0.0);
    for (std::size_t k = 0; k < edges.size(); ++k) {
      const auto& e = edges[k];
      const Linearized lin = linearize(poses[e.from], poses[e.to], e.measured);
      Mat3 w = e.information;
      const double scale = robustWeight(quadratic(w, lin.error), e.robustScale);
      for (double& v : w) v *= scale;
      const Mat3 wFrom = times(w, lin.dFrom), wTo = times(w, lin.dTo);
      const Mat3 hFrom = transposeTimes(lin.dFrom, wFrom);
      const Mat3 hTo = transposeTimes(lin.dTo, wTo);
      for (int i = 0; i < 9; ++i) {
        diagonal[e.from][i] += hFrom[i];
        diagonal[e.to][i] += hTo[i];
      }
      offDiagonal[k] = transposeTimes(lin.dFrom, wTo);
      for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) {
          gradient[3 * e.from + c] += wFrom[r * 3 + c] * lin.error[r];
          gradient[3 * e.to + c] += wTo[r * 3 + c] * lin.error[r];
        }
    }

    // Raise the damping until a step lowers the cost.
    bool improved = false;
    while (!improved && damping < 1e12) {
      solver.setZero();
      for (int i = 0; i < n; ++i) {
        if (fixed[i]) {
          solver.addDiagonal(i, {1, 0, 0, 0, 1, 0, 0, 0, 1});
          continue;
        }
        Mat3 d = diagonal[i];
        for (int k = 0; k < 3; ++k) d[k * 4] += damping * d[k * 4] + 1e-12;
        solver.addDiagonal(i, d);
      }
      for (std::size_t k = 0; k < edges.size(); ++k)
        if (!fixed[edges[k].from] && !fixed[edges[k].to])
          solver.addOffDiagonal(edges[k].from, edges[k].to, offDiagonal[k]);

      if (solver.factor()) {
        for (int i = 0; i < n; ++i)
          for (int c = 0; c < 3; ++c) step[3 * i + c] = fixed[i] ? 0.0 : -gradient[3 * i + c];
        solver.solve(step);
        for (int i = 0; i < n; ++i)
          candidate[i] = {poses[i].x + step[3 * i], poses[i].y + step[3 * i + 1],
                          wrapAngle(poses[i].theta + step[3 * i + 2])};
        const double newCost = totalCost(candidate, edges);
        if (newCost <= cost) {
          improved = true;
          // A small gain only means a minimum if the step was hardly damped.
          report.converged = damping < 1e-3 &&
                             cost - newCost <= options.relativeTolerance * cost + 1e-15;
          poses.swap(candidate);
          cost = newCost;
          damping = std::max(damping * 0.1, 1e-12);
          break;
        }
      }
      damping = std::max(damping * 10.0, 1e-9);
    }
    // No damping helps: this is a minimum up to rounding.
    if (!improved) report.converged = true;
  }
  report.finalCost = cost;
  return report;
}

bool initializePoses(std::vector<Pose2>& poses, const std::vector<PoseEdge>& edges) {
  const int n = static_cast<int>(poses.size());
  if (n == 0) return true;
  std::vector<char> fixed(n, 0);
  fixed[0] = 1;

  BlockCholesky<2> solver;
  solver.analyze(n, freePairs(edges, fixed));
  using Mat2 = BlockCholesky<2>::Block;

  // Headings. Write each as the unit vector u = (cos, sin). A measured turn says
  // u_to = R u_from, which is linear in u once the unit length is ignored.
  std::vector<double> u(2 * n, 0.0);
  solver.setZero();
  auto addWeight = [&](int i, double w) { solver.addDiagonal(i, Mat2{w, 0, 0, w}); };
  addWeight(0, 1.0);
  const Vec2 u0{std::cos(poses[0].theta), std::sin(poses[0].theta)};
  for (const auto& e : edges) {
    const double w = e.information[8];
    const double c = std::cos(e.measured.theta), s = std::sin(e.measured.theta);
    if (!fixed[e.from]) addWeight(e.from, w);
    if (!fixed[e.to]) addWeight(e.to, w);
    if (!fixed[e.from] && !fixed[e.to]) {
      solver.addOffDiagonal(e.from, e.to, Mat2{-w * c, -w * s, w * s, -w * c});
    } else if (fixed[e.from] && !fixed[e.to]) {
      u[2 * e.to] += w * (c * u0.x - s * u0.y);
      u[2 * e.to + 1] += w * (s * u0.x + c * u0.y);
    } else if (!fixed[e.from] && fixed[e.to]) {
      u[2 * e.from] += w * (c * u0.x + s * u0.y);
      u[2 * e.from + 1] += w * (-s * u0.x + c * u0.y);
    }
  }
  if (!solver.factor()) return false;
  solver.solve(u);
  for (int i = 1; i < n; ++i) {
    if (u[2 * i] == 0.0 && u[2 * i + 1] == 0.0) return false;
    poses[i].theta = std::atan2(u[2 * i + 1], u[2 * i]);
  }

  // Positions, with the headings held.
  std::vector<double> t(2 * n, 0.0);
  solver.setZero();
  addWeight(0, 1.0);
  for (const auto& e : edges) {
    const double w = 0.5 * (e.information[0] + e.information[4]);
    const Pose2 heading{0, 0, poses[e.from].theta};
    const Vec2 d = heading * e.measured.translation();
    const Vec2 anchor = poses[0].translation();
    if (!fixed[e.from]) {
      addWeight(e.from, w);
      t[2 * e.from] -= w * d.x;
      t[2 * e.from + 1] -= w * d.y;
      if (fixed[e.to]) {
        t[2 * e.from] += w * anchor.x;
        t[2 * e.from + 1] += w * anchor.y;
      }
    }
    if (!fixed[e.to]) {
      addWeight(e.to, w);
      t[2 * e.to] += w * d.x;
      t[2 * e.to + 1] += w * d.y;
      if (fixed[e.from]) {
        t[2 * e.to] += w * anchor.x;
        t[2 * e.to + 1] += w * anchor.y;
      }
    }
    if (!fixed[e.from] && !fixed[e.to])
      solver.addOffDiagonal(e.from, e.to, Mat2{-w, 0, 0, -w});
  }
  if (!solver.factor()) return false;
  solver.solve(t);
  for (int i = 1; i < n; ++i) {
    poses[i].x = t[2 * i];
    poses[i].y = t[2 * i + 1];
  }
  return true;
}

}  // namespace slam
