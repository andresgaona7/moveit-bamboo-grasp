// Plays a two-point arm move on the fake arm at 100 Hz, waits for arrival,
// then repeats it with one joint stuck to show the timeout report.
//
//   ./fake_arm_demo
#include <cstdio>
#include <vector>

#include "grasp_core/arrival_monitor.hpp"
#include "grasp_core/fake_arm.hpp"
#include "grasp_core/trajectory_player.hpp"

using namespace grasp_core;

namespace {

bool run(bool stuck) {
  const std::vector<double> vmax(6, 1.5);
  const std::vector<double> home(6, 0.0);
  const std::vector<double> target = {0.4, -0.6, 1.2, 0.8, -0.3, 0.5};

  FakeArm arm(home, 0.05, std::vector<double>(6, 2.0));
  if (stuck) arm.stick_joint(2);

  TrajectoryPlayer player(vmax);
  player.set_last_command(home);

  Trajectory traj;
  traj.points.push_back({0.0, home, {}});
  traj.points.push_back({0.5, target, {}});  // deliberately too fast: gets time-scaled
  player.load(traj);
  std::printf("time scale %.2f, scaled duration %.2f s\n", player.time_scale(), player.scaled_duration());

  ArrivalMonitor monitor(0.05, player.scaled_duration() + 1.0);
  monitor.start(target, 0.0);

  const double dt = 0.01;
  for (double t = dt;; t += dt) {
    arm.command(player.step(t, dt));
    arm.step(dt);
    const ArrivalReport r = monitor.update(arm.positions(), t);
    if (r.status != ArrivalStatus::kMoving) {
      std::printf("%s after %.2f s, max joint error %.3f rad\n", to_string(r.status), r.elapsed,
                  r.max_error);
      return r.status == ArrivalStatus::kReached;
    }
  }
}

}  // namespace

int main() {
  std::puts("== normal move");
  const bool ok = run(false);
  std::puts("== joint 3 stuck");
  const bool stuck_ok = run(true);
  return (ok && !stuck_ok) ? 0 : 1;
}
