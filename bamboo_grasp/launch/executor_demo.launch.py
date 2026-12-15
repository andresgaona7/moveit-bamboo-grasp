"""Trajectory executor driving a fake arm, with arrival and timeout reports.

    ros2 launch bamboo_grasp executor_demo.launch.py              # arrives
    ros2 launch bamboo_grasp executor_demo.launch.py stuck_joint:=RF_J3   # times out
Then, in another terminal:
    ros2 run bamboo_grasp send_test_trajectory.py
    ros2 topic echo /trajectory_executor/status
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("stuck_joint", default_value=""),
            Node(
                package="bamboo_grasp",
                executable="fake_arm_node",
                output="screen",
                parameters=[{"stuck_joint": ParameterValue(LaunchConfiguration("stuck_joint"), value_type=str)}],
            ),
            Node(package="bamboo_grasp", executable="trajectory_executor_node", output="screen"),
        ]
    )
