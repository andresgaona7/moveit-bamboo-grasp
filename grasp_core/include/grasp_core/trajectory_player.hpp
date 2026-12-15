// Turns a planned joint trajectory into a stream of joint commands.
//
// This is the ROS-free core of the trajectory executor: it validates a
// trajectory, blends it with the last command when a new plan arrives while
// the arm is moving, slows the whole trajectory down if any joint would go
// faster than its limit, samples it with cubic Hermite splines, and clamps
// each command step to the joint speed limits.
#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace grasp_core {

struct TrajectoryPoint {
  double time = 0.0;              // seconds from the start of the trajectory
  std::vector<double> position;   // rad
  std::vector<double> velocity;   // rad/s, may be empty (treated as zero)
};

struct Trajectory {
  std::vector<TrajectoryPoint> points;
  double duration() const { return points.empty() ? 0.0 : points.back().time; }
};

enum class LoadResult {
  kOk,
  kEmpty,
  kSizeMismatch,
  kTimesNotIncreasing,
};

const char* to_string(LoadResult r);

class TrajectoryPlayer {
 public:
  // max_velocity: one limit per joint, rad/s.
  // blend_delay: how far the new trajectory is pushed back when it is blended
  // with the current command (seconds).
  explicit TrajectoryPlayer(std::vector<double> max_velocity, double blend_delay = 0.02);

  // Loads a new trajectory and restarts the clock. If a command has already
  // been sent, the trajectory is blended: it starts from the last command and
  // every point is shifted by blend_delay, so a new plan never makes the arm
  // jump.
  LoadResult load(Trajectory traj);

  bool has_trajectory() const { return loaded_; }

  // Factor >= 1 by which the trajectory's time is stretched so no joint
  // exceeds its speed limit.
  double time_scale() const { return time_scale_; }

  // Duration of the loaded trajectory after time scaling.
  double scaled_duration() const { return traj_.duration() * time_scale_; }

  // Command at `elapsed` seconds since load(), `dt` seconds after the previous
  // call. Returns the last command if nothing is loaded.
  std::vector<double> step(double elapsed, double dt);

  const std::vector<double>& last_command() const { return last_command_; }

  // Sets the command the next trajectory blends from (for example the
  // measured joint positions at start-up).
  void set_last_command(std::vector<double> q) { last_command_ = std::move(q); }

  // Exposed for tests.
  static std::vector<double> sample_hermite(const Trajectory& traj, double t);
  static double compute_time_scale(const Trajectory& traj, const std::vector<double>& max_velocity);
  static std::vector<double> clamp_step(const std::vector<double>& desired,
                                        const std::vector<double>& previous,
                                        const std::vector<double>& max_velocity, double dt);

 private:
  std::vector<double> max_velocity_;
  double blend_delay_;
  Trajectory traj_;
  bool loaded_ = false;
  double time_scale_ = 1.0;
  std::vector<double> last_command_;
};

}  // namespace grasp_core
