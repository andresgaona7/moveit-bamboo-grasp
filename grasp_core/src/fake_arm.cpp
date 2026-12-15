#include "grasp_core/fake_arm.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace grasp_core {

FakeArm::FakeArm(std::vector<double> initial, double time_constant, std::vector<double> max_velocity)
    : position_(initial),
      command_(std::move(initial)),
      time_constant_(time_constant),
      max_velocity_(std::move(max_velocity)),
      stuck_(position_.size(), false) {}

void FakeArm::step(double dt) {
  if (dt <= 0.0) return;
  const double alpha = time_constant_ > 0.0 ? std::min(1.0, dt / time_constant_) : 1.0;
  for (std::size_t i = 0; i < position_.size() && i < command_.size(); ++i) {
    if (stuck_[i]) continue;
    double delta = alpha * (command_[i] - position_[i]);
    if (i < max_velocity_.size()) {
      const double max_step = max_velocity_[i] * dt;
      delta = std::clamp(delta, -max_step, max_step);
    }
    position_[i] += delta;
  }
}

}  // namespace grasp_core
