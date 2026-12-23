// A simulated two-wheeled robot with a laser scanner and imperfect wheel sensors.
#pragma once

#include "core/rng.hpp"
#include "core/scan.hpp"
#include "sim/world.hpp"

namespace slam {

struct RobotOptions {
  double radius = 0.25;
  double maxSpeed = 1.0;         // m/s
  double maxTurn = 1.6;          // rad/s
  double maxAcceleration = 1.5;  // m/s^2
  double maxTurnAcceleration = 6.0;

  // Wheel odometry. The first two are constant faults, as from a worn wheel, and
  // the others are random. `wheelError` multiplies them all.
  double wheelError = 1.0;
  double scaleBias = 0.015;       // share of the distance
  double driftBias = 0.006;       // radians per metre
  double distanceNoise = 0.02;    // sigma per square root of metres
  double turnNoise = 0.02;        // sigma per square root of radians
  double headingNoise = 0.008;    // radians per square root of metres

  // Laser scanner: a full turn of evenly spaced beams.
  int beams = 360;
  double range = 12.0;
  double rangeNoise = 0.015;      // sigma in metres
  double dropout = 0.005;         // share of beams that return nothing
};

struct Command {
  double speed = 0.0, turn = 0.0;
};

class Robot {
 public:
  Robot(const World& world, const RobotOptions& options, std::uint64_t seed);

  // Moves for `dt` seconds. The robot stops at obstacles.
  void drive(const Command& command, double dt);

  // Motion measured by the wheels since the last call.
  Pose2 readOdometry();
  Scan readLaser(double time);

  const Pose2& truth() const { return pose_; }
  bool blocked() const { return blocked_; }
  RobotOptions& options() { return options_; }

 private:
  const World* world_;
  RobotOptions options_;
  Rng rng_;
  Pose2 pose_;
  Pose2 measured_;  // odometry since the last reading
  Command velocity_;
  bool blocked_ = false;
};

}  // namespace slam
