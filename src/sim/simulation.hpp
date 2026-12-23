// Robot, SLAM and navigation tied together in one closed loop.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "core/slam.hpp"
#include "nav/live_map.hpp"
#include "nav/navigator.hpp"
#include "sim/robot.hpp"
#include "sim/world.hpp"

namespace slam {

struct SimulationOptions {
  std::string world = "office";
  std::uint64_t seed = 1;
  double step = 0.05;          // seconds of simulated time per step
  int stepsPerScan = 2;        // the laser turns ten times a second
  RobotOptions robot;
  NavigatorOptions navigator;
  SlamOptions slam;
};

class Simulation {
 public:
  explicit Simulation(const SimulationOptions& options);

  void step();
  void setManual(std::optional<Command> command) { manual_ = command; }

  double time() const { return time_; }
  const World& world() const { return *world_; }
  const Slam& slam() const { return slam_; }
  Slam& slam() { return slam_; }
  const LiveMap& map() const { return map_; }
  void finishMap() { map_.update(slam_); }  // after the last corrections
  Navigator& navigator() { return navigator_; }
  Robot& robot() { return robot_; }
  const Scan& scan() const { return scan_; }

  // The truth is measured from the starting pose, as the estimates are.
  Pose2 truth() const { return world_->start.between(robot_.truth()); }
  Pose2 odometry() const { return odometry_; }
  const std::vector<Pose2>& nodeTruth() const { return nodeTruth_; }
  const std::vector<Pose2>& nodeOdometry() const { return nodeOdometry_; }
  double distance() const { return distance_; }

 private:
  SimulationOptions options_;
  std::unique_ptr<World> world_;
  Robot robot_;
  Slam slam_;
  LiveMap map_;
  Navigator navigator_;
  std::optional<Command> manual_;
  Command command_;
  Scan scan_;
  Pose2 odometry_;
  std::vector<Pose2> nodeTruth_, nodeOdometry_;
  double time_ = 0.0;
  double distance_ = 0.0;
  std::int64_t steps_ = 0;
};

// Root mean square distance between two trajectories, after the best rigid
// alignment (absolute trajectory error).
double trajectoryError(const std::vector<Pose2>& estimate, const std::vector<Pose2>& truth);

std::vector<Pose2> globalPoses(const Slam& slam);

// Share of the floor the robot could reach that its map shows, 0 to 1. The robot's own
// "explored" only says that it sees nothing left to visit; this compares with the truth.
double floorSeen(const Simulation& sim);

}  // namespace slam
