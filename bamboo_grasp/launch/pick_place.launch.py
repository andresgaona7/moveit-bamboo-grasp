"""Plan (and execute on the mock controllers) the bamboo pick-and-place.

Start the MoveIt demo first, in another terminal:
    ros2 launch panda_upper_body_moveit_config demo.launch.py
Then:
    ros2 launch bamboo_grasp pick_place.launch.py bamboo_x:=0.28 bamboo_y:=-0.15 bamboo_z:=0.25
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

    args = {
        "bamboo_x": "0.28",
        "bamboo_y": "-0.15",
        "bamboo_z": "0.25",
        "execute": "true",
    }
    node = Node(
        package="bamboo_grasp",
        executable="pick_place_node",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            grasp_yaml,
            {
                "bamboo_x": ParameterValue(LaunchConfiguration("bamboo_x"), value_type=float),
                "bamboo_y": ParameterValue(LaunchConfiguration("bamboo_y"), value_type=float),
                "bamboo_z": ParameterValue(LaunchConfiguration("bamboo_z"), value_type=float),
                "execute": ParameterValue(LaunchConfiguration("execute"), value_type=bool),
            },
        ],
    )
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args.items()] + [node])
