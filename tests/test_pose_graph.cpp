#include <sstream>

#include "check.hpp"
#include "core/block_cholesky.hpp"
#include "core/pose_graph.hpp"
#include "core/rng.hpp"
#include "io/g2o.hpp"

using namespace slam;

namespace {

// Random walk with measurements between neighbours and some distant pairs.
PoseGraph randomGraph(int n, int loops, double noise, std::uint64_t seed,
                      std::vector<Pose2>& truth) {
  Rng rng(seed);
  PoseGraph g;
  truth = {Pose2{}};
  for (int i = 1; i < n; ++i)
    truth.push_back(truth.back() * Pose2{rng.uniform(0.5, 1.5), 0, rng.uniform(-0.8, 0.8)});
  auto add = [&](int a, int b) {
    PoseEdge e;
    e.from = a;
    e.to = b;
    e.measured = truth[a].between(truth[b]) *
                 Pose2{rng.gaussian(noise), rng.gaussian(noise), rng.gaussian(noise)};
    e.information = informationFromSigmas(0.1, 0.05);
    g.edges.push_back(e);
  };
  for (int i = 1; i < n; ++i) add(i - 1, i);
  for (int k = 0; k < loops; ++k) {
    const int a = int(rng.uniform() * n), b = int(rng.uniform() * n);
    if (std::abs(a - b) > 1) add(a, b);
  }
  // Starting guess: chain the noisy steps.
  g.poses = {Pose2{}};
  for (int i = 1; i < n; ++i) g.poses.push_back(g.poses.back() * g.edges[i - 1].measured);
  for (int i = 0; i < n; ++i) g.ids.push_back(i);
  return g;
}

double worstPositionError(const std::vector<Pose2>& a, const std::vector<Pose2>& b) {
  double worst = 0;
  for (std::size_t i = 0; i < a.size(); ++i)
    worst = std::max(worst, (a[i].translation() - b[i].translation()).norm());
  return worst;
}

}  // namespace

TEST(pose_compose_and_inverse_cancel) {
  Rng rng(3);
  for (int k = 0; k < 200; ++k) {
    const Pose2 a{rng.uniform(-9, 9), rng.uniform(-9, 9), rng.uniform(-9, 9)};
    const Pose2 b{rng.uniform(-9, 9), rng.uniform(-9, 9), rng.uniform(-3, 3)};
    const Pose2 r = a.between(a * b);
    CHECK_NEAR(r.x, b.x, 1e-9);
    CHECK_NEAR(r.y, b.y, 1e-9);
    CHECK_NEAR(wrapAngle(r.theta - b.theta), 0, 1e-9);
  }
}

TEST(wrap_angle_stays_in_range) {
  for (double a = -20; a < 20; a += 0.01) {
    const double w = wrapAngle(a);
    CHECK(w > -kPi - 1e-12 && w <= kPi + 1e-12);
    CHECK_NEAR(std::cos(w), std::cos(a), 1e-9);
    CHECK_NEAR(std::sin(w), std::sin(a), 1e-9);
  }
}

TEST(cholesky_solves_random_sparse_systems) {
  Rng rng(11);
  for (int trial = 0; trial < 20; ++trial) {
    const int n = 5 + trial * 3;
    std::vector<std::pair<int, int>> edges;
    std::vector<BlockCholesky<3>::Block> blocks;
    for (int k = 0; k < 3 * n; ++k) {
      const int a = int(rng.uniform() * n), b = int(rng.uniform() * n);
      if (a == b) continue;
      edges.push_back({a, b});
      BlockCholesky<3>::Block block;
      for (double& v : block) v = rng.gaussian();
      blocks.push_back(block);
    }
    // Dense copy with a dominant diagonal, so the matrix is positive definite.
    std::vector<double> dense(9 * n * n, 0.0);
    BlockCholesky<3> solver;
    solver.analyze(n, edges);
    solver.setZero();
    auto at = [&](int r, int c) -> double& { return dense[r * 3 * n + c]; };
    for (int i = 0; i < n; ++i) {
      BlockCholesky<3>::Block d{60, 1, 2, 1, 70, 3, 2, 3, 80};
      solver.addDiagonal(i, d);
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) at(3 * i + r, 3 * i + c) += d[r * 3 + c];
    }
    for (std::size_t k = 0; k < edges.size(); ++k) {
      const auto [a, b] = edges[k];
      solver.addOffDiagonal(a, b, blocks[k]);
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
          at(3 * a + r, 3 * b + c) += blocks[k][r * 3 + c];
          at(3 * b + c, 3 * a + r) += blocks[k][r * 3 + c];
        }
    }
    std::vector<double> expected(3 * n), x(3 * n, 0.0);
    for (double& v : expected) v = rng.gaussian();
    for (int r = 0; r < 3 * n; ++r)
      for (int c = 0; c < 3 * n; ++c) x[r] += at(r, c) * expected[c];
    CHECK(solver.factor());
    solver.solve(x);
    for (int i = 0; i < 3 * n; ++i) CHECK_NEAR(x[i], expected[i], 1e-9);
  }
}

TEST(cholesky_rejects_indefinite_matrix) {
  BlockCholesky<2> solver;
  solver.analyze(2, {{0, 1}});
  solver.setZero();
  solver.addDiagonal(0, {1, 0, 0, 1});
  solver.addDiagonal(1, {1, 0, 0, 1});
  solver.addOffDiagonal(0, 1, {5, 0, 0, 0});
  CHECK(!solver.factor());
}

TEST(minimum_degree_keeps_a_tree_free_of_fill) {
  // Eliminating leaves first needs no extra entries, so L has one block per edge.
  Rng rng(5);
  std::vector<std::pair<int, int>> edges;
  const int n = 500;
  for (int i = 1; i < n; ++i) edges.push_back({i, int(rng.uniform() * i)});
  BlockCholesky<3> solver;
  solver.analyze(n, edges);
  CHECK(solver.factorBlocks() == edges.size());
}

TEST(edge_error_is_zero_at_the_measurement) {
  const Pose2 a{1, 2, 0.5}, m{0.3, -0.7, 2.9};
  for (double v : edgeError(a, a * m, m)) CHECK_NEAR(v, 0, 1e-12);
}

TEST(optimizer_recovers_exact_graph) {
  std::vector<Pose2> truth;
  PoseGraph g = randomGraph(200, 80, 0.0, 7, truth);
  Rng rng(8);
  for (std::size_t i = 1; i < g.poses.size(); ++i) {
    g.poses[i].x += rng.gaussian(0.5);
    g.poses[i].y += rng.gaussian(0.5);
    g.poses[i].theta += rng.gaussian(0.2);
  }
  const auto report = optimizePoses(g.poses, g.edges);
  CHECK(report.converged);
  CHECK(report.finalCost < 1e-12);
  CHECK(worstPositionError(g.poses, truth) < 1e-6);
}

TEST(optimizer_stops_where_the_gradient_vanishes) {
  std::vector<Pose2> truth;
  PoseGraph g = randomGraph(120, 60, 0.05, 21, truth);
  const auto report = optimizePoses(g.poses, g.edges);
  CHECK(report.converged);
  CHECK(report.finalCost < report.initialCost);
  // Finite differences of the cost itself, independent of the analytic Jacobians.
  const double h = 1e-5;
  for (int i : {1, 30, 77, 119}) {
    for (int axis = 0; axis < 3; ++axis) {
      auto shifted = [&](double d) {
        auto poses = g.poses;
        (axis == 0 ? poses[i].x : axis == 1 ? poses[i].y : poses[i].theta) += d;
        return totalCost(poses, g.edges);
      };
      CHECK_NEAR((shifted(h) - shifted(-h)) / (2 * h), 0, 0.05);
      CHECK(shifted(0.01) > report.finalCost);
    }
  }
}

TEST(fixed_poses_do_not_move) {
  std::vector<Pose2> truth;
  PoseGraph g = randomGraph(50, 20, 0.05, 4, truth);
  std::vector<char> fixed(50, 0);
  fixed[0] = fixed[25] = 1;
  const Pose2 before = g.poses[25];
  optimizePoses(g.poses, g.edges, fixed);
  CHECK(g.poses[25].x == before.x && g.poses[25].y == before.y);
  CHECK(g.poses[25].theta == before.theta);
}

TEST(robust_loss_contains_a_wrong_loop_closure) {
  std::vector<Pose2> truth;
  PoseGraph g = randomGraph(150, 60, 0.01, 9, truth);
  PoseEdge wrong;
  wrong.from = 10;
  wrong.to = 140;
  wrong.measured = {0, 0, 0};
  wrong.information = informationFromSigmas(0.1, 0.05);
  g.edges.push_back(wrong);

  auto plain = g.poses;
  optimizePoses(plain, g.edges);
  for (std::size_t k = 149; k < g.edges.size(); ++k) g.edges[k].robustScale = 1.0;
  auto robust = g.poses;
  optimizePoses(robust, g.edges);
  CHECK(worstPositionError(robust, truth) < 0.2);
  CHECK(worstPositionError(plain, truth) > 5 * worstPositionError(robust, truth));
}

TEST(initialization_needs_no_starting_guess) {
  std::vector<Pose2> truth;
  const PoseGraph g = randomGraph(400, 200, 0.02, 13, truth);
  auto chained = g.poses;
  const auto reference = optimizePoses(chained, g.edges);

  std::vector<Pose2> poses(g.poses.size());
  CHECK(initializePoses(poses, g.edges));
  CHECK(totalCost(poses, g.edges) < 0.1 * reference.initialCost);
  const auto report = optimizePoses(poses, g.edges);
  CHECK(report.converged);
  CHECK_NEAR(report.finalCost, reference.finalCost, 1e-6 * reference.finalCost);
}

TEST(initialization_reports_a_disconnected_graph) {
  PoseGraph g;
  g.poses.resize(4);
  PoseEdge e;
  e.information = informationFromSigmas(1, 1);
  e.from = 0, e.to = 1;
  g.edges.push_back(e);
  e.from = 2, e.to = 3;
  g.edges.push_back(e);
  CHECK(!initializePoses(g.poses, g.edges));
}

TEST(g2o_round_trip) {
  std::vector<Pose2> truth;
  const PoseGraph g = randomGraph(30, 10, 0.05, 2, truth);
  std::stringstream text;
  writeG2o(text, g);
  PoseGraph back;
  std::string error;
  CHECK(readG2o(text, back, error));
  CHECK(back.poses.size() == g.poses.size());
  CHECK(back.edges.size() == g.edges.size());
  CHECK_NEAR(totalCost(back.poses, back.edges), totalCost(g.poses, g.edges), 1e-9);
}

TEST(g2o_accepts_a_file_with_edges_only) {
  PoseGraph g;
  std::string error;
  std::stringstream text("EDGE_SE2 7 9 1 0 0 1 0 0 1 0 1\nEDGE_SE2 9 3 1 0 0 1 0 0 1 0 1\n");
  CHECK(readG2o(text, g, error));
  CHECK(!g.hasStartingPoses);
  CHECK((g.ids == std::vector<int>{3, 7, 9}));
  CHECK(g.edges[0].from == 1 && g.edges[0].to == 2);
  CHECK(g.edges[1].from == 2 && g.edges[1].to == 0);
}

TEST(g2o_errors_name_the_line) {
  PoseGraph g;
  std::string error;
  std::stringstream text("VERTEX_SE2 0 0 0 0\nEDGE_SE2 0 5 1 0 0 1 0 0 1 0 1\n");
  CHECK(!readG2o(text, g, error));
  CHECK(error.rfind("line 2", 0) == 0);
}
