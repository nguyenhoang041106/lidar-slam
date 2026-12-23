#include "sim/simulation.hpp"

#include <set>
#include <utility>

namespace slam {

Simulation::Simulation(const SimulationOptions& options)
    : options_(options),
      world_(std::make_unique<World>(makeWorld(options.world))),
      robot_(*world_, options.robot, options.seed),
      slam_(options.slam),
      navigator_(options.navigator) {}

void Simulation::step() {
  const Vec2 before = robot_.truth().translation();
  robot_.drive(manual_ ? *manual_ : command_, options_.step);
  distance_ += (robot_.truth().translation() - before).norm();
  time_ += options_.step;
  if (steps_++ % options_.stepsPerScan != 0) return;

  const Pose2 motion = robot_.readOdometry();
  odometry_ = odometry_ * motion;
  scan_ = robot_.readLaser(time_);
  MotionHint hint;
  hint.translation = motion.translation();
  hint.rotation = motion.theta;
  if (slam_.addScan(scan_, hint)) {
    nodeTruth_.push_back(truth());
    nodeOdometry_.push_back(odometry_);
  }
  map_.update(slam_);
  if (!manual_) command_ = navigator_.update(map_.grid(), slam_.pose(), scan_, time_);
}

double trajectoryError(const std::vector<Pose2>& estimate, const std::vector<Pose2>& truth) {
  if (estimate.empty() || estimate.size() != truth.size()) return 0.0;
  const double n = static_cast<double>(estimate.size());
  Vec2 ma, mb;
  for (std::size_t k = 0; k < estimate.size(); ++k) {
    ma = ma + estimate[k].translation() * (1.0 / n);
    mb = mb + truth[k].translation() * (1.0 / n);
  }
  double cosine = 0.0, sine = 0.0;
  for (std::size_t k = 0; k < estimate.size(); ++k) {
    const Vec2 a = estimate[k].translation() - ma, b = truth[k].translation() - mb;
    cosine += a.dot(b);
    sine += a.cross(b);
  }
  const Pose2 turn{0, 0, std::atan2(sine, cosine)};
  double sum = 0.0;
  for (std::size_t k = 0; k < estimate.size(); ++k) {
    const Vec2 e = turn * (estimate[k].translation() - ma) - (truth[k].translation() - mb);
    sum += e.dot(e);
  }
  return std::sqrt(sum / n);
}

std::vector<Pose2> globalPoses(const Slam& slam) {
  std::vector<Pose2> out;
  for (const Node& node : slam.nodes()) out.push_back(node.global);
  return out;
}

double floorSeen(const Simulation& sim) {
  const World& world = sim.world();
  const OccupancyGrid& map = sim.map().grid();
  const Pose2 toMap = world.start.inverse();
  constexpr double kSpacing = 0.25;  // between the places asked about
  constexpr double kRoom = 0.35;     // what the robot needs around it
  constexpr int kNear = 3;           // cells: far away the laser leaves single cells out

  auto seen = [&](const Vec2& place) {
    const Vec2 p = toMap * place;
    const int x = map.cellIndex(p.x), y = map.cellIndex(p.y);
    for (int dy = -kNear; dy <= kNear; ++dy)
      for (int dx = -kNear; dx <= kNear; ++dx)
        if (map.known(x + dx, y + dy)) return true;
    return false;
  };

  // Spread out from the start over everything the robot fits into.
  std::set<std::pair<int, int>> reached{{0, 0}};
  std::vector<std::pair<int, int>> open{{0, 0}};
  std::size_t count = 0;
  while (!open.empty()) {
    const auto [i, j] = open.back();
    open.pop_back();
    count += seen(world.start.translation() + Vec2{i * kSpacing, j * kSpacing});
    for (const auto& [di, dj] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
      const std::pair next{i + di, j + dj};
      const Vec2 place =
          world.start.translation() + Vec2{next.first * kSpacing, next.second * kSpacing};
      if (world.clearance(place) >= kRoom && reached.insert(next).second) open.push_back(next);
    }
  }
  return static_cast<double>(count) / static_cast<double>(reached.size());
}

}  // namespace slam
