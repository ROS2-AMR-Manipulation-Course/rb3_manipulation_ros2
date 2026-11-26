"""Gripper MTC node for the RB3. Needs a running move_group (rb3_moveit_config demo or sim_moveit).
WARNING: with the shipped mtc_params.yaml it plans AND EXECUTES (execute: true). Simulation / fake hardware only;
for plan-only pass overrides:=<yaml with execute: false> (docs/mtc.md).
Examples:
  ros2 launch rb3_mtc mtc.launch.py task:=pick target_object:=red_cube
  ros2 launch rb3_mtc mtc.launch.py task:=home
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from rb3_moveit_config.moveit_config import rb3_moveit_configs


def launch_setup(context):
    moveit_config = rb3_moveit_configs(tool="two_finger")
    params = PathJoinSubstitution([FindPackageShare("rb3_mtc"), "config", "mtc_params.yaml"])
    return [
        Node(
            package="rb3_mtc",
            executable="rb3_mtc_node",
            name="mtc",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                params,
                LaunchConfiguration("overrides"),
                {
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "task": LaunchConfiguration("task"),
                    "target_object": LaunchConfiguration("target_object"),
                    "perception.enabled": ParameterValue(LaunchConfiguration("perception"), value_type=bool),
                },
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("task", default_value="pick", description="home | pick"),
            DeclareLaunchArgument("target_object", default_value="red_cube"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("perception", default_value="false",
                                  description="true: take object poses from ArUco markers (rb3_aruco must be running)."),
            DeclareLaunchArgument(
                "overrides",
                default_value=PathJoinSubstitution([FindPackageShare("rb3_mtc"), "config", "no_overrides.yaml"]),
                description="Extra parameter yaml loaded after mtc_params.yaml (used by the tests).",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
