#include <algorithm>

#include "check.hpp"
#include "core/consistency.hpp"
#include "io/image.hpp"
#include "sim/simulation.hpp"

using namespace slam;

namespace {

Simulation explore(const std::string& world, std::uint64_t seed, double seconds,
                   bool matching = true, bool loops = true) {
  SimulationOptions options;
  options.world = world;
  options.seed = seed;
  options.slam.scanMatching = matching;
  options.slam.loopClosure = loops;
  Simulation sim(options);
  while (sim.time() < seconds && !sim.navigator().explored()) sim.step();
  sim.slam().finish();
  return sim;
}

}  // namespace

TEST(raycast_hits_boxes_and_pillars_at_the_right_distance) {
  World w;
  w.boxes.push_back({{5, 0}, 1, 1, 0});
  w.boxes.push_back({{0, 5}, 1, 1, kPi / 4});
  w.pillars.push_back({{-3, 0}, 0.5});
  CHECK_NEAR(w.raycast({0, 0}, 0, 20), 4.0, 1e-9);
  CHECK_NEAR(w.raycast({0, 0}, kPi / 2, 20), 5 - std::sqrt(2.0), 1e-9);
  CHECK_NEAR(w.raycast({0, 0}, kPi, 20), 2.5, 1e-9);
  CHECK_NEAR(w.raycast({0, 0}, -kPi / 2, 20), 20.0, 1e-9);
  CHECK_NEAR(w.clearance({0, 0}), 2.5, 1e-9);
  CHECK(w.clearance({5, 0.5}) < 0);
}

TEST(robot_never_drives_through_a_wall) {
  const World w = makeWorld("office");
  Robot robot(w, {}, 5);
  Rng rng(5);
  for (int k = 0; k < 4000; ++k) {
    robot.drive({1.0, k % 200 < 100 ? 0.0 : rng.uniform(-1.5, 1.5)}, 0.05);
    CHECK(w.clearance(robot.truth().translation()) >= robot.options().radius);
  }
}

TEST(every_world_has_a_clear_start) {
  for (const auto& name : worldNames()) {
    const World w = makeWorld(name);
    CHECK(w.clearance(w.start.translation()) > 0.4);
  }
}

TEST(trajectory_error_ignores_a_rigid_shift) {
  std::vector<Pose2> a, b;
  const Pose2 shift{3, -2, 1.1};
  for (int k = 0; k < 50; ++k) {
    a.push_back({0.1 * k, std::sin(0.2 * k), 0});
    b.push_back(shift * a.back());
  }
  CHECK_NEAR(trajectoryError(a, b), 0.0, 1e-9);
  b[10].x += 1;
  CHECK(trajectoryError(a, b) > 0.1);
}

TEST(contradiction_is_low_at_the_truth_and_high_through_walls) {
  SimulationOptions options;
  options.world = "office";
  Simulation sim(options);
  while (sim.slam().nodes().size() < 60) sim.step();
  const Submap& submap = sim.slam().submaps().front();
  const Node& node = sim.slam().nodes()[20];
  const Pose2 pose = submap.local.between(node.local);
  CHECK(contradiction(submap.grid, node.points, pose) < 0.08);
  CHECK(contradiction(submap.grid, node.points, Pose2{1.5, 1.5, 0} * pose) > 0.2);
}

TEST(robot_explores_the_corridors_and_maps_them) {
  Simulation sim = explore("corridors", 1, 400);
  CHECK(sim.navigator().explored());
  CHECK(!sim.slam().loops().empty());
  const double wheels = trajectoryError(sim.nodeOdometry(), sim.nodeTruth());
  const double slam = trajectoryError(globalPoses(sim.slam()), sim.nodeTruth());
  CHECK(wheels > 1.0);
  CHECK(slam < 0.15);
}

TEST(robot_looks_into_every_room_of_the_office) {
  Simulation sim = explore("office", 1, 900);
  CHECK(sim.navigator().explored());
  CHECK(floorSeen(sim) > 0.995);
  CHECK(trajectoryError(globalPoses(sim.slam()), sim.nodeTruth()) < 0.15);

  // Recordings have only the revisit check to go by. Here the truth is known, and agrees.
  std::vector<double> distances;
  for (const RevisitCheck& c : checkRevisits(sim.slam())) distances.push_back(c.errorGlobal);
  std::sort(distances.begin(), distances.end());
  CHECK(distances.size() > 20);
  CHECK(!distances.empty() && distances[distances.size() / 2] < 0.03);
}

TEST(robot_finds_doorways_it_only_saw_from_the_side) {
  // This run used to end with a corner room missing.
  Simulation sim = explore("office", 3, 900);
  CHECK(sim.navigator().explored());
  CHECK(floorSeen(sim) > 0.995);
  CHECK(trajectoryError(globalPoses(sim.slam()), sim.nodeTruth()) < 0.15);
}

TEST(robot_drives_on_after_the_map_is_finished) {
  Simulation sim = explore("corridors", 1, 400);
  CHECK(sim.navigator().explored());
  sim.finishMap();
  const double until = sim.time() + 60;
  sim.navigator().setGoal(Vec2{0, 0});
  while (sim.time() < until) sim.step();
  CHECK((sim.slam().pose().translation() - sim.truth().translation()).norm() < 0.3);
  CHECK(sim.truth().translation().norm() < 0.6);
}

TEST(false_matches_in_the_warehouse_are_recognised) {
  // Aisles repeat every 3.2 m, so some matches land in the wrong one. None of
  // those may survive as a trusted loop.
  Simulation sim = explore("warehouse", 1, 400);
  const auto& truth = sim.nodeTruth();
  for (const LoopEdge& loop : sim.slam().loops()) {
    const Pose2 real =
        truth[sim.slam().submaps()[loop.submap].firstNode].between(truth[loop.node]);
    const bool wrong = real.between(loop.measured).translation().norm() > 0.5;
    if (wrong) CHECK(loop.outlier);
  }
  CHECK(trajectoryError(globalPoses(sim.slam()), truth) < 0.15);
}

TEST(turn_search_catches_headings_the_fine_step_misses) {
  Simulation sim = explore("office", 1, 60);
  const Submap& submap = sim.slam().submaps().front();
  ScanMatchOptions fine, searching;
  searching.turnWindow = 0.075;
  int count = 0, missedFine = 0, missedSearching = 0;
  for (int n = submap.firstNode; n <= submap.lastNode; ++n)
    for (double turn : {-0.06, 0.06}) {
      const Node& node = sim.slam().nodes()[n];
      const Pose2 truth = submap.local.between(node.local);
      const Pose2 guess = truth * Pose2{0.0, 0.0, turn};
      auto misses = [&](const ScanMatchOptions& options) {
        const Pose2 found = matchScan(submap.grid, node.points, guess, options).pose;
        return std::abs(truth.between(found).theta) > 0.015;
      };
      ++count;
      missedFine += misses(fine);
      missedSearching += misses(searching);
    }
  CHECK(count > 100);
  CHECK(missedFine > 10);
  CHECK(missedSearching <= 2);
}

TEST(very_poor_wheels_do_not_bend_the_map) {
  SimulationOptions options;
  options.world = "warehouse";
  options.seed = 2;
  options.robot.wheelError = 3.0;
  Simulation sim(options);
  while (sim.time() < 600 && !sim.navigator().explored()) sim.step();
  sim.slam().finish();
  CHECK(sim.navigator().explored());
  CHECK(trajectoryError(globalPoses(sim.slam()), sim.nodeTruth()) < 0.1);
}

TEST(switches_turn_parts_off) {
  Simulation wheels = explore("corridors", 2, 60, false, false);
  CHECK_NEAR(trajectoryError(globalPoses(wheels.slam()), wheels.nodeOdometry()), 0.0, 1e-9);
  Simulation frontEnd = explore("corridors", 2, 60, true, false);
  CHECK(frontEnd.slam().loops().empty());
  CHECK(frontEnd.slam().stats().loopSearches == 0);
}

TEST(same_seed_gives_the_same_run) {
  Simulation a = explore("corridors", 3, 60), b = explore("corridors", 3, 60);
  const auto pa = globalPoses(a.slam()), pb = globalPoses(b.slam());
  CHECK(pa.size() == pb.size());
  bool same = true;
  for (std::size_t k = 0; k < std::min(pa.size(), pb.size()); ++k)
    same = same && pa[k].x == pb[k].x && pa[k].y == pb[k].y && pa[k].theta == pb[k].theta;
  CHECK(same);
}

TEST(goal_driving_arrives) {
  SimulationOptions options;
  options.world = "office";
  Simulation sim(options);
  while (sim.time() < 20) sim.step();
  const Vec2 home{0, 0};
  sim.navigator().setGoal(home);
  while (sim.time() < 80 && (sim.slam().pose().translation() - home).norm() > 0.3) sim.step();
  CHECK((sim.truth().translation() - home).norm() < 0.45);
}
