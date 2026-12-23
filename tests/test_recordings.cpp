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

TEST(rooms_that_look_alike_are_told_apart_without_wheel_sensors) {
  // The same settings and hints as for the recordings: only the turn is known. In
  // this run several offices look alike, and matches between them once bent the map
  // by metres. The simulator knows the truth, so it also tells whether the revisit
  // check, all there is for the recordings, can be trusted.
  SimulationOptions options;
  options.world = "office";
  options.seed = 2;
  Simulation sim(options);
  Slam slam(SlamOptions::forRecordings());
  std::vector<Pose2> truth;
  double heading = 0.0, last = -1.0;
  while (sim.time() < 700 && !sim.navigator().explored()) {
    sim.step();
    if (sim.scan().time == last) continue;
    last = sim.scan().time;
    const double turn = wrapAngle(sim.truth().theta - heading);
    heading = sim.truth().theta;
    if (slam.addScan(sim.scan(), {std::nullopt, turn})) truth.push_back(sim.truth());
  }
  slam.finish();
  CHECK(slam.loops().size() > 100);
  CHECK(trajectoryError(globalPoses(slam), truth) < 0.3);
  const auto checks = checkRevisits(slam);
  CHECK(checks.size() > 20);
  double sum = 0.0;
  for (const RevisitCheck& c : checks) sum += c.errorGlobal;
  CHECK(sum / static_cast<double>(checks.size()) < 0.1);
}

TEST(far_matches_need_neighbours_that_agree) {
  // With no room at all for disagreement, every match that moves the robot far is a
  // doubtful one, and only counts when the scans around it agree.
  SimulationOptions options;
  options.world = "warehouse";
  options.seed = 2;
  Simulation sim(options);
  SlamOptions recordings = SlamOptions::forRecordings();
  recordings.farShift = 0.1;
  recordings.maxContradictionFar = -1.0;
  SlamOptions frontEnd = recordings;
  frontEnd.loopClosure = false;
  Slam slam(recordings), open(frontEnd);
  std::vector<Pose2> truth;
  double heading = 0.0, last = -1.0;
  while (sim.time() < 700 && !sim.navigator().explored()) {
    sim.step();
    if (sim.scan().time == last) continue;
    last = sim.scan().time;
    const double turn = wrapAngle(sim.truth().theta - heading);
    heading = sim.truth().theta;
    if (slam.addScan(sim.scan(), {std::nullopt, turn})) truth.push_back(sim.truth());
    open.addScan(sim.scan(), {std::nullopt, turn});
  }
  slam.finish();
  open.finish();
  int far = 0;
  for (const LoopEdge& loop : slam.loops()) far += loop.shift > recordings.farShift;
  CHECK(far >= recordings.minBackers);
  std::set<std::pair<int, int>> pairs;
  for (const LoopEdge& loop : slam.loops()) CHECK(pairs.insert({loop.submap, loop.node}).second);
  CHECK(trajectoryError(globalPoses(slam), truth) < 0.6);

  // The share of late scans that do not fit the older map falls by a lot.
  const auto share = [](const Slam& run) {
    const auto conflicts = checkConflicts(run);
    CHECK(conflicts.size() > 50);
    double bad = 0;
    for (const Conflict& c : conflicts) bad += c.share > 0.2;
    return bad / static_cast<double>(std::max<std::size_t>(1, conflicts.size()));
  };
  CHECK(share(slam) < 0.3 * share(open));
}
