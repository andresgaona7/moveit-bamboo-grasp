// Bridge from planned motions to a robot's own low-level controller.
//
// Takes a planned JointTrajectory on /joint_trajectory, smooths it (cubic
// Hermite), stretches it if any joint would exceed its speed limit, and
// streams position commands on /joint_commands at a fixed rate. It then keeps
// reading /joint_states and reports, on /trajectory_executor/status, whether
// the arm actually arrived or timed out.
//
// The logic lives in grasp_core (ROS-free, unit-tested); this node only wires
// it to topics.
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "grasp_core/arrival_monitor.hpp"
#include "grasp_core/trajectory_player.hpp"

using grasp_core::ArrivalStatus;

class TrajectoryExecutorNode : public rclcpp::Node {
 public:
  TrajectoryExecutorNode() : Node("trajectory_executor") {
    const double rate = declare_parameter("rate_hz", 100.0);
    const double vmax = declare_parameter("max_joint_velocity", 3.0);
    tolerance_ = declare_parameter("arrival_tolerance", 0.05);
    timeout_margin_ = declare_parameter("arrival_timeout_margin", 2.0);
    max_velocity_ = vmax;

    traj_sub_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/joint_trajectory", rclcpp::QoS(10).reliable(),
        [this](trajectory_msgs::msg::JointTrajectory::SharedPtr msg) { on_trajectory(*msg); });
    state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::JointState::SharedPtr msg) { on_joint_state(*msg); });
    cmd_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_commands", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/trajectory_executor/status", 10);

    period_ = 1.0 / rate;
    timer_ = create_wall_timer(std::chrono::duration<double>(period_), [this] { control_loop(); });
    RCLCPP_INFO(get_logger(), "Trajectory executor ready at %.0f Hz", rate);
  }

 private:
  void on_trajectory(const trajectory_msgs::msg::JointTrajectory& msg) {
    grasp_core::Trajectory traj;
    for (const auto& p : msg.points) {
      traj.points.push_back({rclcpp::Duration(p.time_from_start).seconds(), p.positions, p.velocities});
    }
    if (!player_ || msg.joint_names != joint_names_) {
      // New joint set: start a fresh player, blending from the measured state.
      joint_names_ = msg.joint_names;
      player_ = std::make_unique<grasp_core::TrajectoryPlayer>(
          std::vector<double>(joint_names_.size(), max_velocity_));
      const auto measured = measured_for(joint_names_);
      if (!measured.empty()) player_->set_last_command(measured);
    }
    const auto r = player_->load(std::move(traj));
    if (r != grasp_core::LoadResult::kOk) {
      RCLCPP_ERROR(get_logger(), "Rejected trajectory: %s", grasp_core::to_string(r));
      publish_status(std::string("rejected: ") + grasp_core::to_string(r));
      return;
    }
    start_ = now();
    last_tick_ = start_;
    monitor_ = std::make_unique<grasp_core::ArrivalMonitor>(tolerance_,
                                                            player_->scaled_duration() + timeout_margin_);
    monitor_->start(msg.points.back().positions, 0.0);
    RCLCPP_INFO(get_logger(), "Trajectory loaded: %zu points, %.2f s (time scale %.2f)", msg.points.size(),
                player_->scaled_duration(), player_->time_scale());
    publish_status("moving");
  }

  void on_joint_state(const sensor_msgs::msg::JointState& msg) {
    for (std::size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
      measured_[msg.name[i]] = msg.position[i];
    }
  }

  std::vector<double> measured_for(const std::vector<std::string>& names) const {
    std::vector<double> q;
    for (const auto& n : names) {
      auto it = measured_.find(n);
      if (it == measured_.end()) return {};
      q.push_back(it->second);
    }
    return q;
  }

  void control_loop() {
    if (!player_ || !player_->has_trajectory()) return;
    const auto t = now();
    const double elapsed = (t - start_).seconds();
    const double dt = (t - last_tick_).seconds();
    last_tick_ = t;

    sensor_msgs::msg::JointState cmd;
    cmd.header.stamp = t;
    cmd.name = joint_names_;
    cmd.position = player_->step(elapsed, dt);
    cmd_pub_->publish(cmd);

    if (monitor_ && monitor_->report().status == ArrivalStatus::kMoving) {
      const auto measured = measured_for(joint_names_);
      if (measured.empty()) return;
      const auto r = monitor_->update(measured, elapsed);
      if (r.status == ArrivalStatus::kReached) {
        RCLCPP_INFO(get_logger(), "Target reached after %.2f s (max error %.4f rad)", r.elapsed, r.max_error);
        publish_status("reached");
      } else if (r.status == ArrivalStatus::kTimedOut) {
        RCLCPP_ERROR(get_logger(), "Timeout after %.2f s: max joint error still %.4f rad", r.elapsed,
                     r.max_error);
        publish_status("timeout");
      }
    }
  }

  void publish_status(const std::string& s) {
    std_msgs::msg::String m;
    m.data = s;
    status_pub_->publish(m);
  }

  double max_velocity_ = 3.0;
  double tolerance_ = 0.05;
  double timeout_margin_ = 2.0;
  double period_ = 0.01;
  std::vector<std::string> joint_names_;
  std::map<std::string, double> measured_;
  std::unique_ptr<grasp_core::TrajectoryPlayer> player_;
  std::unique_ptr<grasp_core::ArrivalMonitor> monitor_;
  rclcpp::Time start_, last_tick_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrajectoryExecutorNode>());
  rclcpp::shutdown();
  return 0;
}
