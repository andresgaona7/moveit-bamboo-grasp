// Task-level reachability map: moves a virtual bamboo through a 3D grid and
// runs the *complete* pick-and-place planner at every point (approach, grasp,
// lift, carry, place). Green = the whole task planned, red = it didn't.
//
// Writes a CSV (x, y, z, success, failed_stage) and publishes RViz markers.
//
//   ros2 launch bamboo_grasp reachability.launch.py
//   python3 scripts/plot_reachability.py reachability.csv
//
// This is a planning result, not a hardware success rate.
#include <chrono>
#include <fstream>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "bamboo_grasp/bamboo_task.hpp"
#include "grasp_core/reachability_grid.hpp"

namespace {

visualization_msgs::msg::Marker cell_marker(const grasp_core::CellResult& c, int id, const std::string& frame,
                                            double size) {
  visualization_msgs::msg::Marker m;
  m.header.frame_id = frame;
  m.ns = "reachability";
  m.id = id;
  m.type = visualization_msgs::msg::Marker::CUBE;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.position.x = c.p.x;
  m.pose.position.y = c.p.y;
  m.pose.position.z = c.p.z;
  m.pose.orientation.w = 1.0;
  m.scale.x = m.scale.y = m.scale.z = size;
  m.color.r = c.success ? 0.1f : 0.9f;
  m.color.g = c.success ? 0.8f : 0.1f;
  m.color.b = 0.1f;
  m.color.a = c.success ? 0.6f : 0.25f;
  return m;
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("bamboo_reachability");
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor] { executor.spin(); });

  const auto settings = bamboo_grasp::load_settings(*node);
  grasp_core::GridSpec grid = grasp_core::default_grid();
  auto range = [&](const std::string& axis, grasp_core::Range& r) {
    r.min = node->declare_parameter(axis + "_min", r.min);
    r.max = node->declare_parameter(axis + "_max", r.max);
    r.step = node->declare_parameter(axis + "_step", r.step);
  };
  range("x", grid.x);
  range("y", grid.y);
  range("z", grid.z);
  const std::string csv_path = node->declare_parameter("output_csv", std::string("reachability.csv"));
  const bool exit_when_done = node->declare_parameter("exit_when_done", false);

  auto pub = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/reachability_markers", rclcpp::QoS(1).transient_local());
  visualization_msgs::msg::MarkerArray markers;

  RCLCPP_INFO(node->get_logger(), "Planning the full task at %zu grid points", grid.size());
  const auto t0 = std::chrono::steady_clock::now();

  const bamboo_grasp::BambooTaskBuilder builder(node, settings);
  auto planner = [&](const grasp_core::Point3& p) {
    auto task = builder.build(p.x, p.y, p.z);
    task->enableIntrospection(false);  // hundreds of tasks: don't flood RViz
    try {
      task->init();
    } catch (const moveit::task_constructor::InitStageException& e) {
      RCLCPP_ERROR_STREAM(node->get_logger(), "Task init failed: " << e);
      return grasp_core::PlanOutcome{false, "init"};
    }
    const bool ok = static_cast<bool>(task->plan(1)) && !task->solutions().empty();
    return grasp_core::PlanOutcome{ok, ok ? "" : bamboo_grasp::first_failed_stage(*task)};
  };

  const auto cells = grasp_core::run_grid(grid, planner, [&](std::size_t done, std::size_t total,
                                                              const grasp_core::CellResult& c) {
    RCLCPP_INFO(node->get_logger(), "[%zu/%zu] (%.2f, %.2f, %.2f) %s%s", done, total, c.p.x, c.p.y, c.p.z,
                c.success ? "OK" : "FAIL ", c.failed_stage.c_str());
    markers.markers.push_back(cell_marker(c, static_cast<int>(done), settings.world_frame, grid.x.step * 0.6));
    pub->publish(markers);
  });

  std::ofstream out(csv_path);
  grasp_core::write_csv(out, cells);

  const double minutes =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() / 60.0;
  RCLCPP_INFO(node->get_logger(), "%zu of %zu points planned the full task (%.1f min). CSV: %s",
              grasp_core::success_count(cells), cells.size(), minutes, csv_path.c_str());
  if (const auto box = grasp_core::success_bounds(cells)) {
    RCLCPP_INFO(node->get_logger(), "Successes span x %.2f..%.2f, y %.2f..%.2f, z %.2f..%.2f m", box->min.x,
                box->max.x, box->min.y, box->max.y, box->min.z, box->max.z);
  }

  if (exit_when_done) {
    executor.cancel();
  } else {
    RCLCPP_INFO(node->get_logger(), "Markers stay published; Ctrl-C to exit.");
  }
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
