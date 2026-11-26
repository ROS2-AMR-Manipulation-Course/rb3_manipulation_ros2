"""Display an RB3-1200 model in RViz with joint sliders.

Visualization only: no ros2_control, no controller_manager, no hardware driver.
The xacro is expanded with use_fake_hardware:=true so the (unused) ros2_control
block never references the real rbpodo hardware plugin.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    TextSubstitution,
)
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model_id = LaunchConfiguration("model_id")
    gui = LaunchConfiguration("gui")
    use_rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    model_path = PathJoinSubstitution(
        [
            FindPackageShare("rb3_description"),
            "robots",
            [model_id, TextSubstitution(text=".urdf.xacro")],
        ]
    )

    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                model_path,
                " use_fake_hardware:=true",
            ]
        ),
        value_type=str,
    )

    default_rviz = os.path.join("rviz", "display.rviz")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "model_id",
                default_value="rb3_1200e",
                description="Model in rb3_description/robots: rb3_1200e or rb3_1200e_u.",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                choices=["true", "false"],
                description="Show joint_state_publisher_gui sliders (false: fixed zero pose).",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                choices=["true", "false"],
                description="Start RViz.",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("rb3_description"), default_rviz]
                ),
                description="RViz config file.",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="joint_state_publisher_gui",
                executable="joint_state_publisher_gui",
                condition=IfCondition(gui),
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                condition=UnlessCondition(gui),
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
                condition=IfCondition(use_rviz),
                output="log",
            ),
        ]
    )
