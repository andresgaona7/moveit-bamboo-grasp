// Plans the bamboo pick-and-place with the MoveIt Task Constructor, shows the
// solution in RViz and (optionally) executes it on the mock controllers.
//
//   ros2 launch bamboo_grasp pick_place.launch.py bamboo_x:=0.28 bamboo_y:=-0.15 bamboo_z:=0.25
#include <thread>

#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <rclcpp/rclcpp.hpp>

#include "bamboo_grasp/bamboo_task.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(false);
  auto node = std::make_shared<rclcpp::Node>("bamboo_pick_place", options);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor] { executor.spin(); });

  const auto settings = bamboo_grasp::load_settings(*node);
  const double x = node->declare_parameter("bamboo_x", 0.28);
  const double y = node->declare_parameter("bamboo_y", -0.15);
  const double z = node->declare_parameter("bamboo_z", 0.25);
  const bool execute = node->declare_parameter("execute", true);
  const int max_solutions = static_cast<int>(node->declare_parameter("max_solutions", 5));

  // Show the bamboo in move_group's scene too, so RViz displays it.
  moveit::planning_interface::PlanningSceneInterface psi;
  psi.applyCollisionObject(bamboo_grasp::make_bamboo(settings, x, y, z));

  int rc = 0;
  const bamboo_grasp::BambooTaskBuilder builder(node, settings);
  auto task = builder.build(x, y, z);
  try {
    task->init();
  } catch (const moveit::task_constructor::InitStageException& e) {
    RCLCPP_ERROR_STREAM(node->get_logger(), "Task init failed: " << e);
    rc = 1;
  }

  if (rc == 0) {
    const auto result = task->plan(static_cast<size_t>(max_solutions));
    if (!result || task->solutions().empty()) {
      const auto stage = bamboo_grasp::first_failed_stage(*task);
      RCLCPP_ERROR(node->get_logger(), "Planning failed%s%s", stage.empty() ? "" : " at stage: ",
                   stage.c_str());
      // The per-stage failures stay visible in RViz's Motion Planning Tasks panel.
      task->introspection().publishTaskState();
      rc = 2;
    } else {
      const auto& best = *task->solutions().front();
      RCLCPP_INFO(node->get_logger(), "Found %zu solution(s); best cost %.3f", task->solutions().size(),
                  best.cost());
      task->introspection().publishSolution(best);
      if (execute) {
        const auto exec = task->execute(best);
        if (exec.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
          RCLCPP_ERROR(node->get_logger(), "Execution failed with code %d", exec.val);
          rc = 3;
        } else {
          RCLCPP_INFO(node->get_logger(), "Pick and place executed");
        }
      }
    }
  }

  // Keep the node alive so RViz can still inspect the task.
  RCLCPP_INFO(node->get_logger(), "Done (code %d). Ctrl-C to exit.", rc);
  spinner.join();
  rclcpp::shutdown();
  return rc;
}
