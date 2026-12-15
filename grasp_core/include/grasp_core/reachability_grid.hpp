// Task-level reachability map.
//
// Moves a virtual object through a 3D grid and asks a planner, at each point,
// whether the *whole* task plans (approach, grasp, lift, carry, place), not
// just whether the hand can touch the point. The planner is passed in as a
// function, so the grid logic is tested here without MoveIt and the ROS node
// plugs in the real pick-and-place pipeline.
#pragma once

#include <functional>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

namespace grasp_core {

struct Point3 {
  double x = 0.0, y = 0.0, z = 0.0;
};

struct Range {
  double min = 0.0, max = 0.0, step = 0.05;
  // Number of samples, endpoints included. Robust to floating-point steps.
  std::size_t count() const;
  double at(std::size_t i) const { return min + static_cast<double>(i) * step; }
};

struct GridSpec {
  Range x, y, z;
  std::size_t size() const { return x.count() * y.count() * z.count(); }
  std::vector<Point3> points() const;  // x fastest, then y, then z
};

// The grid from the post: x 0.20–0.40 m, y -0.30–0.20 m, z 0.10–0.50 m, 5 cm.
GridSpec default_grid();

struct CellResult {
  Point3 p;
  bool success = false;
  std::string failed_stage;  // empty on success, or when the planner gives no reason
};

struct PlanOutcome {
  bool success = false;
  std::string failed_stage;
};

using TaskPlanner = std::function<PlanOutcome(const Point3&)>;
using Progress = std::function<void(std::size_t done, std::size_t total, const CellResult&)>;

std::vector<CellResult> run_grid(const GridSpec& grid, const TaskPlanner& plan,
                                 const Progress& progress = nullptr);

struct Box {
  Point3 min, max;
};

// Bounding box of the successful cells, or nothing if none succeeded.
std::optional<Box> success_bounds(const std::vector<CellResult>& cells);

std::size_t success_count(const std::vector<CellResult>& cells);

// CSV with header "x,y,z,success,failed_stage".
void write_csv(std::ostream& out, const std::vector<CellResult>& cells);

}  // namespace grasp_core
