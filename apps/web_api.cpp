// The functions the web page calls, compiled to WebAssembly. tests/web.test.mjs runs them in Node.
//
// One run is active at a time: a simulated robot or a recording. The page advances
// it, then reads the result through pointers into this module's memory. A pointer
// stays valid until the next call.
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "core/slam.hpp"
#include "io/scan_log.hpp"
#include "nav/live_map.hpp"
#include "sim/simulation.hpp"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define SLAM_API extern "C" EMSCRIPTEN_KEEPALIVE
#else
#define SLAM_API extern "C"
#endif

using namespace slam;

namespace {

struct Recording {
  explicit Recording(std::vector<RecordedScan> scans, const SlamOptions& options)
      : log(std::move(scans)), slam(options) {}
  std::vector<RecordedScan> log;
  std::size_t next = 0;
  Slam slam;
  LiveMap map{0.1};
};

std::unique_ptr<Simulation> sim;
std::unique_ptr<Recording> recording;
bool finished = false;
std::vector<float> floats;

const Slam& engine() { return sim ? sim->slam() : recording->slam; }
bool running() { return sim || recording; }
const OccupancyGrid& grid() { return sim ? sim->map().grid() : recording->map.grid(); }

void push(const Pose2& p) {
  floats.push_back(static_cast<float>(p.x));
  floats.push_back(static_cast<float>(p.y));
  floats.push_back(static_cast<float>(p.theta));
}

void push(const Vec2& p) {
  floats.push_back(static_cast<float>(p.x));
  floats.push_back(static_cast<float>(p.y));
}

float* result() {
  if (floats.empty()) floats.push_back(0.0f);
  return floats.data();
}

double now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

SLAM_API void* allocate(int bytes) { return std::malloc(static_cast<std::size_t>(bytes)); }
SLAM_API void release(void* p) { std::free(p); }

// World: 0 office, 1 warehouse, 2 corridors.
SLAM_API void startSimulation(int world, int seed, double wheelError, int loopClosure,
                              int scanMatching) {
  SimulationOptions options;
  const auto names = worldNames();
  options.world = names[static_cast<std::size_t>(world) % names.size()];
  options.seed = static_cast<std::uint64_t>(seed);
  options.robot.wheelError = wheelError;
  options.slam.loopClosure = loopClosure != 0;
  options.slam.scanMatching = scanMatching != 0;
  recording.reset();
  sim = std::make_unique<Simulation>(options);
  finished = false;
}

// Returns the length of the recording in seconds, or a negative number if it is damaged.
SLAM_API double startRecording(const std::uint8_t* bytes, int size, int loopClosure) {
  sim.reset();
  recording.reset();
  finished = false;
  if (size < 8 || std::string(bytes, bytes + 8) != "SCANLOG1") return -1.0;
  SlamOptions options = SlamOptions::forRecordings();
  options.loopClosure = loopClosure != 0;
  recording = std::make_unique<Recording>(parseScanLog({bytes, bytes + size}), options);
  const auto& log = recording->log;
  return log.empty() ? 0.0 : log.back().scan.time - log.front().scan.time;
}

// Goes on until the run reaches `until` seconds or `budget` seconds of computing
// have passed. Returns the time reached.
SLAM_API double advance(double until, double budget) {
  const double stop = now() + budget;
  if (sim) {
    while (sim->time() < until && now() < stop && !finished) {
      if (sim->navigator().explored()) {
        finished = sim->slam().finishSome(5);
        if (finished) sim->finishMap();
      } else {
        sim->step();
      }
    }
    return sim->time();
  }
  if (!recording || recording->log.empty()) return 0.0;
  const double begin = recording->log.front().scan.time;
  auto time = [&] {
    const std::size_t last = recording->next == 0 ? 0 : recording->next - 1;
    return recording->log[last].scan.time - begin;
  };
  auto atEnd = [] { return recording->next == recording->log.size(); };
  while (!finished && (time() < until || atEnd()) && now() < stop) {
    if (atEnd()) {
      finished = recording->slam.finishSome(5);
    } else {
      const RecordedScan& record = recording->log[recording->next++];
      recording->slam.addScan(record.scan, {std::nullopt, record.turn});
    }
  }
  recording->map.update(recording->slam);
  return time();
}

SLAM_API int isFinished() { return finished; }

// Sends the simulated robot to a point of the map, or back to exploring.
SLAM_API void driveTo(double x, double y) {
  if (!sim) return;
  sim->navigator().setGoal(Vec2{x, y});
  finished = false;
}
SLAM_API void explore() {
  if (!sim) return;
  sim->navigator().setGoal(std::nullopt);
  finished = false;
}

// Changes that take effect in the middle of a run.
SLAM_API void setWheelError(double factor) {
  if (sim) sim->robot().options().wheelError = factor;
}

// Numbers for the page, in the order that web/engine.js lists.
SLAM_API float* summary() {
  floats.clear();
  if (!running()) return result();
  const Slam& slam = engine();
  push(slam.pose());
  push(sim ? sim->truth() : Pose2{});
  push(sim ? sim->odometry() : slam.localPose());
  int outliers = 0;
  for (const LoopEdge& loop : slam.loops()) outliers += loop.outlier;
  floats.push_back(static_cast<float>(slam.nodes().size()));
  floats.push_back(static_cast<float>(slam.submaps().size()));
  floats.push_back(static_cast<float>(slam.loops().size()));
  floats.push_back(static_cast<float>(outliers));
  floats.push_back(static_cast<float>(slam.stats().optimizations));
  floats.push_back(static_cast<float>(1000.0 * slam.stats().lastOptimizeSeconds));
  floats.push_back(static_cast<float>(slam.nodes().empty() ? 0.0 : slam.nodes().back().travelled));
  return result();
}

// The trajectory as best known now: x, y per node.
SLAM_API float* trajectory() {
  floats.clear();
  if (running())
    for (const Node& node : engine().nodes()) push(node.global.translation());
  return result();
}

// The same nodes without corrections: by the wheels alone in the simulator, by scan
// matching alone in a recording.
SLAM_API float* uncorrected() {
  floats.clear();
  if (sim)
    for (const Pose2& p : sim->nodeOdometry()) push(p.translation());
  else if (recording)
    for (const Node& node : recording->slam.nodes()) push(node.local.translation());
  return result();
}

SLAM_API float* trueTrajectory() {
  floats.clear();
  if (sim)
    for (const Pose2& p : sim->nodeTruth()) push(p.translation());
  return result();
}

// Loops as x, y, x, y, outlier: the node, and the place in the old map it was tied to.
SLAM_API float* loops() {
  floats.clear();
  if (running())
    for (const LoopEdge& loop : engine().loops()) {
      const Submap& submap = engine().submaps()[static_cast<std::size_t>(loop.submap)];
      push(engine().nodes()[static_cast<std::size_t>(loop.node)].global.translation());
      push(engine().nodes()[static_cast<std::size_t>(submap.anchor())].global.translation());
      floats.push_back(loop.outlier ? 1.0f : 0.0f);
    }
  return result();
}

// End points of the newest scan in the robot's own frame.
SLAM_API int scanSize() {
  if (sim) return static_cast<int>(sim->scan().hits.size());
  if (recording && recording->next > 0)
    return static_cast<int>(recording->log[recording->next - 1].scan.hits.size());
  return 0;
}
SLAM_API float* scanPoints() {
  floats.clear();
  if (scanSize() > 0) {
    const Scan& scan = sim ? sim->scan() : recording->log[recording->next - 1].scan;
    for (const Vec2& p : scan.hits) push(p);
  }
  return result();
}

SLAM_API int pathSize() {
  return sim ? static_cast<int>(sim->navigator().path().size()) : 0;
}
SLAM_API float* path() {
  floats.clear();
  if (sim)
    for (const Vec2& p : sim->navigator().path()) push(p);
  return result();
}

// The real walls of the simulated building, seen from the robot's start: corner
// points of boxes (eight numbers each).
SLAM_API int boxCount() { return sim ? static_cast<int>(sim->world().boxes.size()) : 0; }
SLAM_API float* boxes() {
  floats.clear();
  if (sim) {
    const Pose2 toStart = sim->world().start.inverse();
    for (const Box& box : sim->world().boxes) {
      const Pose2 at = toStart * Pose2{box.center.x, box.center.y, box.angle};
      push(at * Vec2{box.halfX, box.halfY});
      push(at * Vec2{-box.halfX, box.halfY});
      push(at * Vec2{-box.halfX, -box.halfY});
      push(at * Vec2{box.halfX, -box.halfY});
    }
  }
  return result();
}
SLAM_API int pillarCount() { return sim ? static_cast<int>(sim->world().pillars.size()) : 0; }
SLAM_API float* pillars() {
  floats.clear();
  if (sim) {
    const Pose2 toStart = sim->world().start.inverse();
    for (const Pillar& pillar : sim->world().pillars) {
      push(toStart * pillar.center);
      floats.push_back(static_cast<float>(pillar.radius));
    }
  }
  return result();
}

// The map: a byte per cell, 0 unknown, 1 free to 255 occupied.
SLAM_API int mapWidth() { return running() ? grid().width() : 0; }
SLAM_API int mapHeight() { return running() ? grid().height() : 0; }
SLAM_API int mapMinX() { return running() ? grid().minX() : 0; }
SLAM_API int mapMinY() { return running() ? grid().minY() : 0; }
SLAM_API double mapResolution() { return running() ? grid().resolution() : 0.1; }
SLAM_API const std::uint8_t* mapCells() { return running() ? grid().cells().data() : nullptr; }
