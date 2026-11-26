"""Drawing world: Gazebo with a table, a drawing board and an ISO A2 sheet, plus the RB3 with the marker tool.

SIMULATION ONLY. Wraps sim.launch.py (world rb3_drawing.sdf, tool marker). Never starts a real driver.
  ros2 launch rb3_sim drawing.launch.py headless:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("rb3_sim"), "launch", "sim.launch.py"])),
        launch_arguments={"headless": LaunchConfiguration("headless"), "world": "rb3_drawing.sdf",
                          "world_name": "rb3_drawing", "tool": LaunchConfiguration("tool"),
                          "suction_objects": "none"}.items())
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("tool", default_value="marker", choices=["auto", "none", "two_finger", "vacuum", "marker"]),
        sim,
    ])
