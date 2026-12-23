#include "sim/simulation.hpp"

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

}  // namespace slam
