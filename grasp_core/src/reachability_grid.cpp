#include "grasp_core/reachability_grid.hpp"

#include <algorithm>
#include <cmath>
#include <ostream>

namespace grasp_core {

std::size_t Range::count() const {
  if (step <= 0.0 || max < min) return 0;
  return static_cast<std::size_t>(std::floor((max - min) / step + 1e-9)) + 1;
}

std::vector<Point3> GridSpec::points() const {
  std::vector<Point3> out;
  out.reserve(size());
  for (std::size_t k = 0; k < z.count(); ++k)
    for (std::size_t j = 0; j < y.count(); ++j)
      for (std::size_t i = 0; i < x.count(); ++i) out.push_back({x.at(i), y.at(j), z.at(k)});
  return out;
}

GridSpec default_grid() {
  return GridSpec{{0.20, 0.40, 0.05}, {-0.30, 0.20, 0.05}, {0.10, 0.50, 0.05}};
}

std::vector<CellResult> run_grid(const GridSpec& grid, const TaskPlanner& plan,
                                 const Progress& progress) {
  const auto pts = grid.points();
  std::vector<CellResult> out;
  out.reserve(pts.size());
  for (const auto& p : pts) {
    const PlanOutcome r = plan(p);
    out.push_back({p, r.success, r.success ? std::string{} : r.failed_stage});
    if (progress) progress(out.size(), pts.size(), out.back());
  }
  return out;
}

std::optional<Box> success_bounds(const std::vector<CellResult>& cells) {
  std::optional<Box> box;
  for (const auto& c : cells) {
    if (!c.success) continue;
    if (!box) {
      box = Box{c.p, c.p};
      continue;
    }
    box->min = {std::min(box->min.x, c.p.x), std::min(box->min.y, c.p.y), std::min(box->min.z, c.p.z)};
    box->max = {std::max(box->max.x, c.p.x), std::max(box->max.y, c.p.y), std::max(box->max.z, c.p.z)};
  }
  return box;
}

std::size_t success_count(const std::vector<CellResult>& cells) {
  return static_cast<std::size_t>(
      std::count_if(cells.begin(), cells.end(), [](const CellResult& c) { return c.success; }));
}

void write_csv(std::ostream& out, const std::vector<CellResult>& cells) {
  out << "x,y,z,success,failed_stage\n";
  for (const auto& c : cells) {
    out << c.p.x << ',' << c.p.y << ',' << c.p.z << ',' << (c.success ? 1 : 0) << ','
        << c.failed_stage << '\n';
  }
}

}  // namespace grasp_core
