// The bamboo pick-and-place task, built with the MoveIt Task Constructor.
//
// The same builder is used by the pick-and-place demo and by the reachability
// test, so the map measures exactly the task the application runs.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/task.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/rclcpp.hpp>

namespace bamboo_grasp {

struct TaskSettings {
  std::string arm_group = "rf_arm_group";
  std::string hand_group = "rf_gripper_group";
  std::string hand_frame = "RF_tcp";
  std::string world_frame = "world";
  std::string object_id = "bamboo";

  // Links allowed to touch the bamboo: the gripper, plus the last arm links,
  // which touch it by design during a grasp.
  std::vector<std::string> contact_links = {"RF_gripper_L1", "RF_gripper_L2", "RF_L7", "RF_L6"};

  double bamboo_radius = 0.012;  // m
  double bamboo_length = 0.20;   // m

  // Grasp search: angles around the bamboo, IK solutions per grasp pose,
  // and the joint-space distance under which two solutions count as the same.
  int grasp_angles = 32;
  int max_ik_solutions = 32;
  double min_ik_solution_distance = 0.1;  // rad
  bool try_flipped_palm = true;

  double approach_min = 0.03, approach_max = 0.08;  // m, along the hand's x axis
  double lift_min = 0.03, lift_max = 0.08;          // m, straight up
  double retreat_min = 0.03, retreat_max = 0.08;    // m
  std::vector<double> place_offset = {0.0, 0.10, 0.0};  // place = pick + offset, world frame

  double connect_timeout = 5.0;  // s, per Connect stage
};

// Planning scene object for a vertical bamboo stick centred at (x, y, z).
moveit_msgs::msg::CollisionObject make_bamboo(const TaskSettings& s, double x, double y, double z);

// Builds the full task for a bamboo at (x, y, z). The robot model and the
// planners are loaded once and shared by every task this builder makes, so
// the reachability test can build hundreds of tasks cheaply.
//
// The start state is the arm group's "home" pose with the hand open, so
// planning does not depend on the live robot state (and the reachability test
// can run without one).
class BambooTaskBuilder {
 public:
  BambooTaskBuilder(rclcpp::Node::SharedPtr node, TaskSettings settings);

  std::unique_ptr<moveit::task_constructor::Task> build(double x, double y, double z) const;

  const TaskSettings& settings() const { return s_; }

 private:
  rclcpp::Node::SharedPtr node_;
  TaskSettings s_;
  moveit::core::RobotModelConstPtr model_;
  moveit::task_constructor::solvers::PlannerInterfacePtr sampling_;
  moveit::task_constructor::solvers::PlannerInterfacePtr interpolation_;
  moveit::task_constructor::solvers::PlannerInterfacePtr cartesian_;
};

// Name of the first leaf stage that failed and produced no solution, or an
// empty string. Used to say *why* a cell of the reachability map is red.
std::string first_failed_stage(const moveit::task_constructor::Task& task);

TaskSettings load_settings(rclcpp::Node& node);

}  // namespace bamboo_grasp
