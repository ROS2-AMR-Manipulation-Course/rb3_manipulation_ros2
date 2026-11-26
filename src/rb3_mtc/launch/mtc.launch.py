"""MTC node (plan-only in 7a/7b) for the RB3. Needs a running move_group (rb3_moveit_config demo or sim_moveit).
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
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context):
    moveit_config = (
        MoveItConfigsBuilder("rb3", package_name="rb3_moveit_config")
        .robot_description(
            file_path="config/rb3.urdf.xacro",
            mappings={"model_id": "rb3_1200e", "with_gripper": "true", "use_fake_hardware": "true"},
        )
        .robot_description_semantic(file_path="config/rb3.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )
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
