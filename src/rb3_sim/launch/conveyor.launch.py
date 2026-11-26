"""Mini production line: Gazebo world with a roller conveyor and a carton spawner, plus the RB3 with the vacuum tool.

SIMULATION ONLY. Wraps sim.launch.py (world rb3_conveyor.sdf, tool vacuum). Never starts a real driver.
  ros2 launch rb3_sim conveyor.launch.py headless:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    headless = LaunchConfiguration("headless")
    spawn = LaunchConfiguration("spawn_packages")
    tool = LaunchConfiguration("tool")
    interval = LaunchConfiguration("interval")
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("rb3_sim"), "launch", "sim.launch.py"])),
        launch_arguments={"headless": headless, "world": "rb3_conveyor.sdf", "world_name": "rb3_conveyor",
                          "tool": tool, "suction_objects": "none"}.items())
    spawner = Node(package="rb3_sim", executable="package_spawner.py", output="screen",
                   parameters=[{"use_sim_time": True, "world_name": "rb3_conveyor", "interval": interval}],
                   condition=IfCondition(spawn))
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("spawn_packages", default_value="true", choices=["true", "false"],
                              description="Put cartons on the belt (false: empty line)."),
        DeclareLaunchArgument("interval", default_value="6.0", description="Seconds between cartons."),
        DeclareLaunchArgument("tool", default_value="vacuum", choices=["auto", "none", "two_finger", "vacuum", "marker"]),
        sim,
        spawner,
    ])
