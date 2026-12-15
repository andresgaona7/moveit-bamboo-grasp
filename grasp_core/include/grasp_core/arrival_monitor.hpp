// "Did the arm actually get there?"
//
// A plan that was sent is not a plan that was followed. After a trajectory is
// published, the arrival monitor keeps reading the measured joints and decides
// whether the arm reached the target within a tolerance, or reports a timeout
// with the remaining error instead of carrying on.
#pragma once

#include <vector>

namespace grasp_core {

enum class ArrivalStatus { kMoving, kReached, kTimedOut };

const char* to_string(ArrivalStatus s);

struct ArrivalReport {
  ArrivalStatus status = ArrivalStatus::kMoving;
  double max_error = 0.0;  // largest joint error at the last update, rad
  double elapsed = 0.0;    // seconds since start()
};

class ArrivalMonitor {
 public:
  ArrivalMonitor(double tolerance, double timeout) : tolerance_(tolerance), timeout_(timeout) {}

  void start(std::vector<double> target, double now);

  // Feed the latest measured joints. Once reached or timed out, the result is
  // final until the next start().
  ArrivalReport update(const std::vector<double>& measured, double now);

  const ArrivalReport& report() const { return report_; }

  static double max_abs_error(const std::vector<double>& a, const std::vector<double>& b);

 private:
  double tolerance_;
  double timeout_;
  std::vector<double> target_;
  double start_time_ = 0.0;
  ArrivalReport report_;
};

}  // namespace grasp_core
