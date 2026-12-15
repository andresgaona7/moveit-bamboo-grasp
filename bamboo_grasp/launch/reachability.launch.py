"""Task-level reachability map over a 3D grid (defaults: the post's 5 cm grid).

Start the MoveIt demo first to watch the map fill in RViz (optional):
    ros2 launch panda_upper_body_moveit_config demo.launch.py
Then:
    ros2 launch bamboo_grasp reachability.launch.py output_csv:=$PWD/reachability.csv
For a quick run, use a coarser grid, e.g. step:=0.10
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("panda_upper_body", package_name="panda_upper_body_moveit_config")
        .robot_description(file_path="config/panda_upper_body.urdf.xacro")
        .robot_description_semantic(file_path="config/panda_upper_body.srdf")
        .joint_limits(file_path="config/joint_limits.yaml")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )
    grasp_yaml = os.path.join(get_package_share_directory("bamboo_grasp"), "config", "grasp.yaml")
    step = ParameterValue(LaunchConfiguration("step"), value_type=float)

    node = Node(
        package="bamboo_grasp",
        executable="reachability_node",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            grasp_yaml,
            {
                "x_min": 0.20, "x_max": 0.40, "x_step": step,
                "y_min": -0.30, "y_max": 0.20, "y_step": step,
                "z_min": 0.10, "z_max": 0.50, "z_step": step,
                "output_csv": LaunchConfiguration("output_csv"),
                "exit_when_done": ParameterValue(LaunchConfiguration("exit_when_done"), value_type=bool),
            },
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("step", default_value="0.05"),
            DeclareLaunchArgument("output_csv", default_value="reachability.csv"),
            DeclareLaunchArgument("exit_when_done", default_value="false"),
            node,
        ]
    )
