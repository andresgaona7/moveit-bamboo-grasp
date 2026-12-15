// A stand-in for the real arm, so the executor can be tested without hardware.
//
// Each joint follows its command like a first-order lag with a speed limit.
// A joint can be "stuck" at a position to simulate a blocked or unpowered
// motor, which is how the timeout path is tested.
#pragma once

#include <optional>
#include <vector>

namespace grasp_core {

class FakeArm {
 public:
  FakeArm(std::vector<double> initial, double time_constant, std::vector<double> max_velocity);

  void command(const std::vector<double>& q) { command_ = q; }
  void step(double dt);
  const std::vector<double>& positions() const { return position_; }

  void stick_joint(std::size_t joint) { stuck_.at(joint) = true; }

 private:
  std::vector<double> position_;
  std::vector<double> command_;
  double time_constant_;
  std::vector<double> max_velocity_;
  std::vector<bool> stuck_;
};

}  // namespace grasp_core
