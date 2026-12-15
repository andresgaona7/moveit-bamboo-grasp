#include "grasp_core/arrival_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace grasp_core {

const char* to_string(ArrivalStatus s) {
  switch (s) {
    case ArrivalStatus::kMoving: return "moving";
    case ArrivalStatus::kReached: return "reached";
    case ArrivalStatus::kTimedOut: return "timed out";
  }
  return "unknown";
}

void ArrivalMonitor::start(std::vector<double> target, double now) {
  target_ = std::move(target);
  start_time_ = now;
  report_ = ArrivalReport{};
}

double ArrivalMonitor::max_abs_error(const std::vector<double>& a, const std::vector<double>& b) {
  if (a.size() != b.size()) return std::numeric_limits<double>::infinity();
  double e = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) e = std::max(e, std::abs(a[i] - b[i]));
  return e;
}

ArrivalReport ArrivalMonitor::update(const std::vector<double>& measured, double now) {
  if (report_.status != ArrivalStatus::kMoving) return report_;
  report_.elapsed = now - start_time_;
  report_.max_error = max_abs_error(measured, target_);
  if (report_.max_error < tolerance_) {
    report_.status = ArrivalStatus::kReached;
  } else if (report_.elapsed > timeout_) {
    report_.status = ArrivalStatus::kTimedOut;
  }
  return report_;
}

}  // namespace grasp_core
