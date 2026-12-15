// Stand-in for the robot's low-level controller: follows /joint_commands with
// a first-order lag and publishes /joint_states. Set `stuck_joint` to a joint
// name to see the executor report a timeout.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "grasp_core/fake_arm.hpp"

class FakeArmNode : public rclcpp::Node {
 public:
  FakeArmNode() : Node("fake_arm") {
    names_ = declare_parameter("joints", std::vector<std::string>{"RF_J1", "RF_J2", "RF_J3", "RF_J4", "RF_J5",
                                                                  "RF_J6"});
    auto initial = declare_parameter("initial_positions", std::vector<double>{0.5, 0.0, 0.0, 1.0, 0.0, 0.0});
    initial.resize(names_.size(), 0.0);
    const double tau = declare_parameter("time_constant", 0.05);
    const double vmax = declare_parameter("max_joint_velocity", 3.0);
    const std::string stuck = declare_parameter("stuck_joint", std::string(""));
    arm_ = std::make_unique<grasp_core::FakeArm>(initial, tau, std::vector<double>(names_.size(), vmax));
    for (std::size_t i = 0; i < names_.size(); ++i) {
      if (names_[i] == stuck) {
        arm_->stick_joint(i);
        RCLCPP_WARN(get_logger(), "Joint %s is stuck", stuck.c_str());
      }
    }

    cmd_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_commands", 10, [this](sensor_msgs::msg::JointState::SharedPtr msg) {
          std::vector<double> q = arm_->positions();
          for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
            for (std::size_t j = 0; j < names_.size(); ++j) {
              if (names_[j] == msg->name[i]) q[j] = msg->position[i];
            }
          }
          arm_->command(q);
        });
    state_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] {
      arm_->step(0.005);
      sensor_msgs::msg::JointState s;
      s.header.stamp = now();
      s.name = names_;
      s.position = arm_->positions();
      state_pub_->publish(s);
    });
  }

 private:
  std::vector<std::string> names_;
  std::unique_ptr<grasp_core::FakeArm> arm_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr cmd_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FakeArmNode>());
  rclcpp::shutdown();
  return 0;
}
