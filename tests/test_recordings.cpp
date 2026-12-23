#include <algorithm>
#include <cstring>
#include <set>
#include <stdexcept>

#include "check.hpp"
#include "core/consistency.hpp"
#include "core/rng.hpp"
#include "io/scan_log.hpp"
#include "sim/simulation.hpp"

using namespace slam;

namespace {

std::vector<RecordedScan> sample() {
  std::vector<RecordedScan> log(3);
  Rng rng(1);
  for (std::size_t k = 0; k < log.size(); ++k) {
    log[k].scan.time = 1405.25 + 0.1 * static_cast<double>(k);
    log[k].turn = 0.01 * static_cast<double>(k);
    for (std::size_t p = 0; p < 5 * k; ++p)
      log[k].scan.hits.push_back({rng.uniform(-30, 30), rng.uniform(-30, 30)});
  }
  return log;
}

bool rejected(const std::vector<std::uint8_t>& bytes) {
  try {
    parseScanLog(bytes);
  } catch (const std::runtime_error&) {
    return true;
  }
  return false;
}

}  // namespace

TEST(scan_log_survives_a_round_trip) {
  const auto log = sample();
  const auto back = parseScanLog(formatScanLog(log));
  CHECK(back.size() == log.size());
  for (std::size_t k = 0; k < std::min(back.size(), log.size()); ++k) {
    CHECK_NEAR(back[k].scan.time, log[k].scan.time, 1e-12);
    CHECK_NEAR(back[k].turn, log[k].turn, 1e-8);
    CHECK(back[k].scan.hits.size() == log[k].scan.hits.size());
    for (std::size_t p = 0; p < log[k].scan.hits.size(); ++p)
      CHECK((back[k].scan.hits[p] - log[k].scan.hits[p]).norm() < 0.0015);
  }
}

TEST(damaged_scan_logs_are_rejected) {
  const auto bytes = formatScanLog(sample());
  CHECK(rejected({}));
  CHECK(rejected({'S', 'C', 'A', 'N'}));
  auto other = bytes;
  other[0] = 'X';
  CHECK(rejected(other));
  // Cut in the middle of a scan's header and of its points.
  CHECK(rejected({bytes.begin(), bytes.begin() + 15}));
  CHECK(rejected({bytes.begin(), bytes.end() - 3}));
  // A point count far beyond the end of the data.
  auto huge = bytes;
  const std::uint32_t count = 0xffffffffu;
  std::memcpy(&huge[8 + 12], &count, sizeof count);
  CHECK(rejected(huge));
}

TEST(rooms_that_look_alike_are_told_apart) {
  // Several offices look alike, and with poor wheels the map alone cannot tell which one
  // the robot is in. The settings are those for recordings. The simulator knows the truth,
  // so it also tells whether the revisit check, all there is for recordings, can be trusted.
  SimulationOptions options;
  options.world = "office";
  options.seed = 4;
  options.robot.wheelError = 3.0;
  Simulation sim(options);

  const SlamOptions usual = SlamOptions::forRecordings();
  SlamOptions scoreOnly = usual;  // accepts what fits well, whatever contradicts it
  scoreOnly.maxContradiction = scoreOnly.maxContradictionFar = 1.0;
  SlamOptions doubting = usual;  // every match needs neighbours that agree
  doubting.farShift = 0.0;
  doubting.maxContradictionFar = -1.0;
  SlamOptions neverSure = doubting;
  neverSure.minBackers = 1000000;
  Slam slam(usual), byScore(scoreOnly), byNeighbours(doubting), byNone(neverSure);

  std::vector<Pose2> truth;
  Pose2 wheels;
  double last = -1.0;
  while (sim.time() < 400 && !sim.navigator().explored()) {
    sim.step();
    if (sim.scan().time == last) continue;
    last = sim.scan().time;
    const Pose2 motion = wheels.between(sim.odometry());
    wheels = sim.odometry();
    const MotionHint hint{motion.translation(), motion.theta};
    if (slam.addScan(sim.scan(), hint)) truth.push_back(sim.truth());
    for (Slam* other : {&byScore, &byNeighbours, &byNone}) other->addScan(sim.scan(), hint);
  }
  for (Slam* run : {&slam, &byScore, &byNeighbours, &byNone}) run->finish();

  CHECK(trajectoryError(globalPoses(byScore), truth) > 1.0);
  CHECK(byNone.loops().empty());
  for (const Slam* run : {&slam, &byNeighbours}) {
    CHECK(run->loops().size() > 20);
    CHECK(trajectoryError(globalPoses(*run), truth) < 0.2);
    std::set<std::pair<int, int>> pairs;
    for (const LoopEdge& loop : run->loops())
      CHECK(pairs.insert({loop.submap, loop.node}).second);
  }

  std::vector<double> distances;
  for (const RevisitCheck& c : checkRevisits(slam)) distances.push_back(c.errorGlobal);
  std::sort(distances.begin(), distances.end());
  CHECK(distances.size() > 20);
  CHECK(!distances.empty() && distances[distances.size() / 2] < 0.05);
}
