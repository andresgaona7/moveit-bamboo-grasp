#include "grasp_core/trajectory_player.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace grasp_core {

const char* to_string(LoadResult r) {
  switch (r) {
    case LoadResult::kOk: return "ok";
    case LoadResult::kEmpty: return "empty trajectory";
    case LoadResult::kSizeMismatch: return "trajectory point size mismatch";
    case LoadResult::kTimesNotIncreasing: return "trajectory times not increasing";
  }
  return "unknown";
}

TrajectoryPlayer::TrajectoryPlayer(std::vector<double> max_velocity, double blend_delay)
    : max_velocity_(std::move(max_velocity)), blend_delay_(blend_delay) {}

LoadResult TrajectoryPlayer::load(Trajectory traj) {
  if (traj.points.empty()) return LoadResult::kEmpty;

  const std::size_t n = traj.points.front().position.size();
  double prev_time = -1.0;
  for (auto& p : traj.points) {
    if (p.position.size() != n) return LoadResult::kSizeMismatch;
    if (p.velocity.empty()) p.velocity.assign(n, 0.0);
    if (p.velocity.size() != n) return LoadResult::kSizeMismatch;
    if (p.time <= prev_time) return LoadResult::kTimesNotIncreasing;
    prev_time = p.time;
  }

  // Blend with the command already being sent: start from it, at rest, and
  // push the new trajectory back a little so the spline has room to turn.
  if (last_command_.size() == n) {
    for (auto& p : traj.points) p.time += blend_delay_;
    TrajectoryPoint start;
    start.time = 0.0;
    start.position = last_command_;
    start.velocity.assign(n, 0.0);
    traj.points.insert(traj.points.begin(), std::move(start));
  }

  time_scale_ = compute_time_scale(traj, max_velocity_);
  traj_ = std::move(traj);
  loaded_ = true;
  return LoadResult::kOk;
}

std::vector<double> TrajectoryPlayer::step(double elapsed, double dt) {
  if (!loaded_) return last_command_;

  double t = elapsed / time_scale_;
  t = std::min(t, traj_.duration());
  std::vector<double> q = sample_hermite(traj_, t);

  if (last_command_.size() != q.size()) last_command_ = q;
  q = clamp_step(q, last_command_, max_velocity_, dt);
  last_command_ = q;
  return q;
}

double TrajectoryPlayer::compute_time_scale(const Trajectory& traj,
                                            const std::vector<double>& max_velocity) {
  double scale = 1.0;
  for (std::size_t i = 1; i < traj.points.size(); ++i) {
    const auto& a = traj.points[i - 1];
    const auto& b = traj.points[i];
    const double dt = b.time - a.time;
    if (dt <= 1e-9) continue;
    const std::size_t nj = std::min(b.position.size(), max_velocity.size());
    for (std::size_t j = 0; j < nj; ++j) {
      if (max_velocity[j] <= 0.0) continue;
      const double segment_vel = (b.position[j] - a.position[j]) / dt;
      double ratio = std::abs(segment_vel) / max_velocity[j];
      if (j < b.velocity.size()) ratio = std::max(ratio, std::abs(b.velocity[j]) / max_velocity[j]);
      scale = std::max(scale, ratio);
    }
  }
  return scale;
}

std::vector<double> TrajectoryPlayer::sample_hermite(const Trajectory& traj, double t) {
  const auto& pts = traj.points;
  if (pts.empty()) return {};
  if (t <= pts.front().time) return pts.front().position;
  if (t >= pts.back().time) return pts.back().position;

  // First segment whose end time is at or after t.
  auto it = std::lower_bound(pts.begin(), pts.end(), t,
                             [](const TrajectoryPoint& p, double v) { return p.time < v; });
  const TrajectoryPoint& p1 = *it;
  const TrajectoryPoint& p0 = *(it - 1);

  const double h = p1.time - p0.time;
  if (h <= 1e-9) return p1.position;

  const double s = (t - p0.time) / h;
  const double s2 = s * s;
  const double s3 = s2 * s;
  const double h00 = 2 * s3 - 3 * s2 + 1;
  const double h10 = s3 - 2 * s2 + s;
  const double h01 = -2 * s3 + 3 * s2;
  const double h11 = s3 - s2;

  std::vector<double> q(p0.position.size());
  for (std::size_t j = 0; j < q.size(); ++j) {
    q[j] = h00 * p0.position[j] + h10 * h * p0.velocity[j] + h01 * p1.position[j] +
           h11 * h * p1.velocity[j];
  }
  return q;
}

std::vector<double> TrajectoryPlayer::clamp_step(const std::vector<double>& desired,
                                                 const std::vector<double>& previous,
                                                 const std::vector<double>& max_velocity,
                                                 double dt) {
  if (dt <= 1e-6) return previous;
  std::vector<double> out = desired;
  const std::size_t n = std::min({desired.size(), previous.size(), max_velocity.size()});
  for (std::size_t i = 0; i < n; ++i) {
    const double max_step = max_velocity[i] * dt;
    out[i] = previous[i] + std::clamp(desired[i] - previous[i], -max_step, max_step);
  }
  return out;
}

}  // namespace grasp_core
