#include <gtest/gtest.h>

#include "grasp_core/arrival_monitor.hpp"
#include "grasp_core/fake_arm.hpp"
#include "grasp_core/trajectory_player.hpp"

using namespace grasp_core;

TEST(ArrivalMonitor, ReachedWithinTolerance) {
  ArrivalMonitor m(0.05, 5.0);
  m.start({1.0, 2.0}, 10.0);
  EXPECT_EQ(m.update({0.0, 0.0}, 10.1).status, ArrivalStatus::kMoving);
  const auto r = m.update({0.97, 2.04}, 11.0);
  EXPECT_EQ(r.status, ArrivalStatus::kReached);
  EXPECT_NEAR(r.max_error, 0.04, 1e-12);
  EXPECT_NEAR(r.elapsed, 1.0, 1e-12);
}

TEST(ArrivalMonitor, TimesOutAndReportsRemainingError) {
  ArrivalMonitor m(0.05, 5.0);
  m.start({1.0}, 0.0);
  EXPECT_EQ(m.update({0.5}, 4.9).status, ArrivalStatus::kMoving);
  const auto r = m.update({0.6}, 5.1);
  EXPECT_EQ(r.status, ArrivalStatus::kTimedOut);
  EXPECT_NEAR(r.max_error, 0.4, 1e-12);
}

TEST(ArrivalMonitor, ResultIsLatchedUntilRestart) {
  ArrivalMonitor m(0.05, 1.0);
  m.start({0.0}, 0.0);
  ASSERT_EQ(m.update({1.0}, 2.0).status, ArrivalStatus::kTimedOut);
  EXPECT_EQ(m.update({0.0}, 2.1).status, ArrivalStatus::kTimedOut);
  m.start({0.0}, 3.0);
  EXPECT_EQ(m.update({0.0}, 3.1).status, ArrivalStatus::kReached);
}

TEST(ArrivalMonitor, WrongJointCountNeverCountsAsArrived) {
  ArrivalMonitor m(0.05, 1.0);
  m.start({0.0, 0.0}, 0.0);
  EXPECT_EQ(m.update({0.0}, 0.5).status, ArrivalStatus::kMoving);
}

namespace {

// Executor + fake arm closed loop at 100 Hz; returns the final report.
ArrivalReport play_on_fake_arm(bool stuck_joint) {
  const std::vector<double> home(3, 0.0);
  const std::vector<double> target = {0.5, -0.8, 1.0};
  FakeArm arm(home, 0.05, {2.0, 2.0, 2.0});
  if (stuck_joint) arm.stick_joint(1);

  TrajectoryPlayer player({1.0, 1.0, 1.0});
  player.set_last_command(home);
  Trajectory traj;
  traj.points.push_back({0.0, home, {}});
  traj.points.push_back({1.0, target, {}});
  EXPECT_EQ(player.load(traj), LoadResult::kOk);

  ArrivalMonitor monitor(0.02, player.scaled_duration() + 1.0);
  monitor.start(target, 0.0);
  const double dt = 0.01;
  for (double t = dt; t < 30.0; t += dt) {
    arm.command(player.step(t, dt));
    arm.step(dt);
    const auto r = monitor.update(arm.positions(), t);
    if (r.status != ArrivalStatus::kMoving) return r;
  }
  return monitor.report();
}

}  // namespace

TEST(ExecutorOnFakeArm, ArmArrives) {
  const auto r = play_on_fake_arm(false);
  EXPECT_EQ(r.status, ArrivalStatus::kReached);
}

TEST(ExecutorOnFakeArm, StuckJointIsReportedAsTimeout) {
  const auto r = play_on_fake_arm(true);
  EXPECT_EQ(r.status, ArrivalStatus::kTimedOut);
  EXPECT_NEAR(r.max_error, 0.8, 1e-9);  // the stuck joint never left home
}
