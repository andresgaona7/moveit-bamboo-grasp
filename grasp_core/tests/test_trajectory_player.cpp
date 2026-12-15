#include <gtest/gtest.h>

#include "grasp_core/trajectory_player.hpp"

using namespace grasp_core;

namespace {

Trajectory two_points(double t1, std::vector<double> q0, std::vector<double> q1) {
  Trajectory traj;
  traj.points.push_back({0.0, std::move(q0), {}});
  traj.points.push_back({t1, std::move(q1), {}});
  return traj;
}

}  // namespace

TEST(TrajectoryPlayer, RejectsEmptyTrajectory) {
  TrajectoryPlayer player({1.0});
  EXPECT_EQ(player.load(Trajectory{}), LoadResult::kEmpty);
  EXPECT_FALSE(player.has_trajectory());
}

TEST(TrajectoryPlayer, RejectsPointSizeMismatch) {
  TrajectoryPlayer player({1.0, 1.0});
  Trajectory traj = two_points(1.0, {0.0, 0.0}, {1.0});
  EXPECT_EQ(player.load(traj), LoadResult::kSizeMismatch);
}

TEST(TrajectoryPlayer, RejectsNonIncreasingTimes) {
  TrajectoryPlayer player({1.0});
  Trajectory traj = two_points(0.0, {0.0}, {1.0});
  EXPECT_EQ(player.load(traj), LoadResult::kTimesNotIncreasing);
}

TEST(TrajectoryPlayer, HermiteHitsKnotsAndIsSmoothBetween) {
  Trajectory traj = two_points(2.0, {0.0}, {1.0});
  traj.points[0].velocity = {0.0};
  traj.points[1].velocity = {0.0};
  EXPECT_DOUBLE_EQ(TrajectoryPlayer::sample_hermite(traj, 0.0)[0], 0.0);
  EXPECT_DOUBLE_EQ(TrajectoryPlayer::sample_hermite(traj, 2.0)[0], 1.0);
  // Zero end velocities: the midpoint of a cubic Hermite is exactly halfway,
  // and a quarter of the way in time it is below a straight line (eases in).
  EXPECT_NEAR(TrajectoryPlayer::sample_hermite(traj, 1.0)[0], 0.5, 1e-12);
  EXPECT_NEAR(TrajectoryPlayer::sample_hermite(traj, 0.5)[0], 0.15625, 1e-12);
  // Outside the time range, hold the end points.
  EXPECT_DOUBLE_EQ(TrajectoryPlayer::sample_hermite(traj, -1.0)[0], 0.0);
  EXPECT_DOUBLE_EQ(TrajectoryPlayer::sample_hermite(traj, 5.0)[0], 1.0);
}

TEST(TrajectoryPlayer, HermiteUsesKnotVelocities) {
  // A straight line with matching velocities is reproduced exactly.
  Trajectory traj;
  traj.points.push_back({0.0, {0.0}, {0.5}});
  traj.points.push_back({2.0, {1.0}, {0.5}});
  for (double t : {0.3, 0.9, 1.7}) {
    EXPECT_NEAR(TrajectoryPlayer::sample_hermite(traj, t)[0], 0.5 * t, 1e-12);
  }
}

TEST(TrajectoryPlayer, TimeScaleStretchesTooFastTrajectories) {
  // 2 rad in 1 s on a joint limited to 0.5 rad/s: must run 4x slower.
  Trajectory traj = two_points(1.0, {0.0, 0.0}, {2.0, 0.1});
  EXPECT_DOUBLE_EQ(TrajectoryPlayer::compute_time_scale(traj, {0.5, 1.0}), 4.0);
}

TEST(TrajectoryPlayer, TimeScaleNeverSpeedsUp) {
  Trajectory traj = two_points(10.0, {0.0}, {0.1});
  EXPECT_DOUBLE_EQ(TrajectoryPlayer::compute_time_scale(traj, {1.0}), 1.0);
}

TEST(TrajectoryPlayer, ClampStepRespectsSpeedLimit) {
  const auto q = TrajectoryPlayer::clamp_step({1.0, -1.0, 0.001}, {0.0, 0.0, 0.0}, {1.0, 2.0, 1.0}, 0.01);
  EXPECT_DOUBLE_EQ(q[0], 0.01);
  EXPECT_DOUBLE_EQ(q[1], -0.02);
  EXPECT_DOUBLE_EQ(q[2], 0.001);
}

TEST(TrajectoryPlayer, ClampStepHoldsOnZeroDt) {
  const auto q = TrajectoryPlayer::clamp_step({1.0}, {0.3}, {1.0}, 0.0);
  EXPECT_DOUBLE_EQ(q[0], 0.3);
}

TEST(TrajectoryPlayer, StepEndsAtTheGoal) {
  TrajectoryPlayer player({10.0});
  ASSERT_EQ(player.load(two_points(1.0, {0.0}, {1.0})), LoadResult::kOk);
  std::vector<double> q;
  for (double t = 0.01; t < 1.5; t += 0.01) q = player.step(t, 0.01);
  EXPECT_NEAR(q[0], 1.0, 1e-9);
}

TEST(TrajectoryPlayer, NewPlanBlendsFromLastCommandWithoutJump) {
  TrajectoryPlayer player({10.0});
  ASSERT_EQ(player.load(two_points(1.0, {0.0}, {1.0})), LoadResult::kOk);
  std::vector<double> q;
  for (double t = 0.01; t <= 0.5 + 1e-9; t += 0.01) q = player.step(t, 0.01);
  const double mid = q[0];
  ASSERT_GT(mid, 0.2);
  ASSERT_LT(mid, 0.8);

  // A new plan arrives mid-motion, starting somewhere else entirely.
  ASSERT_EQ(player.load(two_points(1.0, {-1.0}, {-1.0})), LoadResult::kOk);
  const double first = player.step(0.0, 0.01)[0];
  EXPECT_NEAR(first, mid, 1e-9) << "the blended plan must start at the last command";
}

TEST(TrajectoryPlayer, EmptyVelocitiesAreZeroFilled) {
  TrajectoryPlayer player({10.0});
  Trajectory traj = two_points(1.0, {0.0, 0.0}, {1.0, 1.0});
  EXPECT_EQ(player.load(traj), LoadResult::kOk);
}
