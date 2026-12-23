#include "sim/robot.hpp"

#include <algorithm>

namespace slam {

Robot::Robot(const World& world, const RobotOptions& options, std::uint64_t seed)
    : world_(&world), options_(options), rng_(seed), pose_(world.start) {}

void Robot::drive(const Command& command, double dt) {
  auto approach = [](double from, double to, double step) {
    return from + std::clamp(to - from, -step, step);
  };
  velocity_.speed = approach(velocity_.speed,
                             std::clamp(command.speed, -options_.maxSpeed, options_.maxSpeed),
                             options_.maxAcceleration * dt);
  velocity_.turn =
      approach(velocity_.turn, std::clamp(command.turn, -options_.maxTurn, options_.maxTurn),
               options_.maxTurnAcceleration * dt);

  // Exact motion along an arc.
  const double turn = velocity_.turn * dt, forward = velocity_.speed * dt;
  const double chord = std::abs(turn) < 1e-9 ? forward : forward * std::sin(turn / 2) / (turn / 2);
  Pose2 step{chord * std::cos(turn / 2), chord * std::sin(turn / 2), turn};
  const Pose2 next = pose_ * step;
  blocked_ = world_->clearance(next.translation()) < options_.radius;
  if (blocked_) {
    velocity_.speed = 0.0;
    step = {0, 0, turn};
  }
  pose_ = pose_ * step;

  const double distance = blocked_ ? 0.0 : forward;
  const double e = options_.wheelError;
  const double root = std::sqrt(std::abs(distance));
  const double measuredDistance =
      distance * (1.0 + e * options_.scaleBias) + rng_.gaussian(e * options_.distanceNoise * root);
  const double measuredTurn = turn + e * options_.driftBias * distance +
                              rng_.gaussian(e * options_.headingNoise * root) +
                              rng_.gaussian(e * options_.turnNoise * std::sqrt(std::abs(turn)));
  measured_ = measured_ * Pose2{measuredDistance * std::cos(measuredTurn / 2),
                                measuredDistance * std::sin(measuredTurn / 2), measuredTurn};
}

Pose2 Robot::readOdometry() {
  const Pose2 out = measured_;
  measured_ = {};
  return out;
}

Scan Robot::readLaser(double time) {
  Scan scan;
  scan.time = time;
  for (int k = 0; k < options_.beams; ++k) {
    const double angle = 2.0 * kPi * k / options_.beams;
    const double noise = rng_.gaussian(options_.rangeNoise);
    if (rng_.uniform() < options_.dropout) continue;
    const double r = world_->raycast(pose_.translation(), pose_.theta + angle, options_.range);
    const Vec2 dir{std::cos(angle), std::sin(angle)};
    if (r >= options_.range)
      scan.misses.push_back(dir * options_.range);
    else
      scan.hits.push_back(dir * std::max(0.05, r + noise));
  }
  return scan;
}

}  // namespace slam
