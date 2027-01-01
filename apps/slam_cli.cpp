// Command line front end. Run without arguments for help.
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <initializer_list>
#include <map>
#include <stdexcept>
#include <string>

#include "core/consistency.hpp"
#include "core/slam.hpp"
#include "io/g2o.hpp"
#include "io/image.hpp"
#include "io/scan_log.hpp"
#include "sim/simulation.hpp"

using namespace slam;

namespace {

const char* kHelp =
    "slam sim [--world office|warehouse|corridors] [--seed N] [--wheel-error X]\n"
    "         [--minutes M] [--mode full|no-loops|wheels] [--out PREFIX]\n"
    "    Lets a simulated robot explore a building and map it.\n"
    "slam run LOG.scans [--mode full|no-loops] [--out PREFIX]\n"
    "    Maps a recording made with tools/bag_to_scans.py.\n"
    "slam graph IN.g2o [OUT.g2o]\n"
    "    Optimises a pose graph from no starting guess.\n";

using Arguments = std::map<std::string, std::string>;

Arguments parse(int argc, char** argv, int from, std::initializer_list<const char*> known) {
  Arguments out;
  for (int k = from; k < argc; k += 2) {
    if (std::strncmp(argv[k], "--", 2) != 0 || k + 1 >= argc)
      throw std::invalid_argument(std::string("unexpected argument: ") + argv[k]);
    const std::string name = argv[k] + 2;
    if (std::find(known.begin(), known.end(), name) == known.end())
      throw std::invalid_argument("unknown option: --" + name);
    out[name] = argv[k + 1];
  }
  return out;
}

std::string get(const Arguments& a, const std::string& key, const std::string& fallback) {
  const auto it = a.find(key);
  return it == a.end() ? fallback : it->second;
}

double number(const Arguments& a, const std::string& key, const std::string& fallback) {
  const std::string text = get(a, key, fallback);
  char* end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  if (text.empty() || *end != '\0' || !std::isfinite(value))
    throw std::invalid_argument("--" + key + " needs a number, not '" + text + "'");
  return value;
}

std::uint64_t wholeNumber(const Arguments& a, const std::string& key,
                          const std::string& fallback) {
  const std::string text = get(a, key, fallback);
  std::uint64_t value = 0;
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
  if (error != std::errc{} || end != text.data() + text.size())
    throw std::invalid_argument("--" + key + " needs a number, not '" + text + "'");
  return value;
}

double seconds(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

void setMode(SlamOptions& options, const std::string& mode) {
  if (mode != "full" && mode != "no-loops" && mode != "wheels")
    throw std::invalid_argument("unknown mode: " + mode);
  options.loopClosure = mode == "full";
  options.scanMatching = mode != "wheels";
}

int runSimulation(const Arguments& a) {
  SimulationOptions options;
  options.world = get(a, "world", "office");
  options.seed = wholeNumber(a, "seed", "1");
  options.robot.wheelError = number(a, "wheel-error", "1");
  setMode(options.slam, get(a, "mode", "full"));
  const double limit = 60.0 * number(a, "minutes", "30");

  const auto start = std::chrono::steady_clock::now();
  Simulation sim(options);
  while (sim.time() < limit && !sim.navigator().explored()) sim.step();
  const double driving = seconds(start);
  sim.slam().finish();

  const auto estimate = globalPoses(sim.slam());
  int outliers = 0;
  for (const auto& loop : sim.slam().loops()) outliers += loop.outlier;
  const SlamStats& stats = sim.slam().stats();
  std::printf("%s seed %s: %s after %.0f s and %.0f m\n", options.world.c_str(),
              get(a, "seed", "1").c_str(),
              sim.navigator().explored() ? "explored" : "NOT fully explored", sim.time(),
              sim.distance());
  std::printf("  %.1f %% of the floor it can reach is on the map\n", 100.0 * floorSeen(sim));
  std::printf("  position error (RMS): wheels %.3f m, SLAM %.3f m\n",
              trajectoryError(sim.nodeOdometry(), sim.nodeTruth()),
              trajectoryError(estimate, sim.nodeTruth()));
  std::printf("  %zu nodes, %zu submaps, %zu loops (%d outliers), %d optimisations\n",
              sim.slam().nodes().size(), sim.slam().submaps().size(), sim.slam().loops().size(),
              outliers, stats.optimizations);
  std::printf("  %.1f s of computing: matching %.1f, loops %.1f, optimising %.1f\n", driving,
              stats.matchSeconds, stats.loopSeconds, stats.optimizeSeconds);
  if (a.count("out")) {
    Image image = Image::fromGrid(sim.slam().renderMap());
    image.trace(estimate, {42, 120, 214});
    image.writePng(a.at("out") + ".png");
  }
  return 0;
}

double percentile(std::vector<double> values, double share) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  return values[static_cast<std::size_t>(share * (values.size() - 1))];
}

int runRecording(const std::string& path, const Arguments& a) {
  const auto log = readScanLog(path);
  SlamOptions options = SlamOptions::forRecordings();
  setMode(options, get(a, "mode", "full"));
  const auto start = std::chrono::steady_clock::now();
  Slam slam(options);
  for (const auto& record : log) slam.addScan(record.scan, {std::nullopt, record.turn});
  slam.finish();
  const double took = seconds(start);

  const auto estimate = globalPoses(slam);
  double length = 0.0;
  for (std::size_t k = 1; k < estimate.size(); ++k)
    length += estimate[k - 1].between(estimate[k]).translation().norm();
  int outliers = 0;
  for (const auto& loop : slam.loops()) outliers += loop.outlier;
  const SlamStats& stats = slam.stats();
  std::printf("%s: %zu scans over %.0f s, %.0f m walked\n", path.c_str(), log.size(),
              log.empty() ? 0.0 : log.back().scan.time - log.front().scan.time, length);
  std::printf("  %zu nodes, %zu submaps, %zu loops (%d outliers)\n", slam.nodes().size(),
              slam.submaps().size(), slam.loops().size(), outliers);
  std::printf("  %.1f s of computing: matching %.1f, loops %.1f, optimising %.1f\n", took,
              stats.matchSeconds, stats.loopSeconds, stats.optimizeSeconds);
  std::vector<double> global, local;
  for (const auto& check : checkRevisits(slam)) {
    global.push_back(check.errorGlobal);
    local.push_back(check.errorLocal);
  }
  std::printf("  %zu places checked with unused scans, distance between visits (median, 90%%):\n"
              "    without loop closure %.3f m, %.3f m; with it %.3f m, %.3f m\n",
              global.size(), percentile(local, 0.5), percentile(local, 0.9),
              percentile(global, 0.5), percentile(global, 0.9));
  const auto conflicts = checkConflicts(slam);
  const auto bad = std::count_if(conflicts.begin(), conflicts.end(),
                                 [](const Conflict& c) { return c.share > 0.35; });
  std::printf("  %zd of %zu late scans contradict an earlier map of the same place\n", bad,
              conflicts.size());
  if (a.count("conflicts"))
    for (const Conflict& c : conflicts)
      std::printf("%d %d %.3f\n", c.submap, c.node, c.share);
  if (a.count("out")) {
    Image image = Image::fromGrid(slam.renderMap());
    image.trace(estimate, {42, 120, 214});
    image.writePng(a.at("out") + ".png");
  }
  return 0;
}

int runGraph(int argc, char** argv) {
  std::ifstream in(argv[2]);
  if (!in) throw std::runtime_error(std::string("cannot read ") + argv[2]);
  PoseGraph graph;
  std::string problem;
  if (!readG2o(in, graph, problem)) throw std::runtime_error(problem);
  const auto start = std::chrono::steady_clock::now();
  if (!initializePoses(graph.poses, graph.edges)) throw std::runtime_error("graph is not connected");
  const OptimizeReport report = optimizePoses(graph.poses, graph.edges);
  std::printf("%zu poses, %zu edges: error %.6g -> %.6g in %d iterations, %.3f s\n",
              graph.poses.size(), graph.edges.size(), report.initialCost, report.finalCost,
              report.iterations, seconds(start));
  if (argc > 3) {
    std::ofstream out(argv[3]);
    writeG2o(out, graph);
    if (!out.flush()) throw std::runtime_error(std::string("cannot write ") + argv[3]);
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string command = argc > 1 ? argv[1] : "";
    if (command == "sim") return runSimulation(
          parse(argc, argv, 2, {"world", "seed", "wheel-error", "minutes", "mode", "out"}));
    if (command == "run" && argc > 2) return runRecording(argv[2], parse(argc, argv, 3, {"mode", "out", "conflicts"}));
    if (command == "graph" && argc > 2) return runGraph(argc, argv);
    std::fputs(kHelp, command.empty() || command == "--help" ? stdout : stderr);
    return command.empty() || command == "--help" ? 0 : 2;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "slam: %s\n", e.what());
    return 1;
  }
}
