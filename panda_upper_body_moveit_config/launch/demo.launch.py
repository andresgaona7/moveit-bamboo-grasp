"""MoveIt 2 + mock controllers + RViz for the simplified panda upper body.

    ros2 launch panda_upper_body_moveit_config demo.launch.py

Starts robot_state_publisher, ros2_control with mock hardware (the "fake
controllers"), move_group with the MoveIt Task Constructor execute capability,
and RViz.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def build_moveit_config():
    return (
        MoveItConfigsBuilder("panda_upper_body", package_name="panda_upper_body_moveit_config")
        .robot_description(file_path="config/panda_upper_body.urdf.xacro")
        .robot_description_semantic(file_path="config/panda_upper_body.srdf")
        .joint_limits(file_path="config/joint_limits.yaml")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )


def generate_launch_description():
    moveit_config = build_moveit_config()
    pkg = get_package_share_directory("panda_upper_body_moveit_config")

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"capabilities": "move_group/ExecuteTaskSolutionCapability"},
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", os.path.join(pkg, "config", "moveit.rviz")],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="log",
        parameters=[moveit_config.robot_description],
    )

    ros2_control = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="log",
        parameters=[os.path.join(pkg, "config", "ros2_controllers.yaml")],
        remappings=[("/controller_manager/robot_description", "/robot_description")],
    )

    controllers = [
        "joint_state_broadcaster",
        "rf_arm_controller",
        "lf_arm_controller",
        "rf_gripper_controller",
        "lf_gripper_controller",
        "head_controller",
    ]
    spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=controllers + ["--controller-manager", "/controller_manager"],
        output="log",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            robot_state_publisher,
            ros2_control,
            spawner,
            move_group,
            rviz,
        ]
    )
