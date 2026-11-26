"""Gazebo + MoveIt (rb3_moveit_config sim_moveit, pick-place world) + simulated D435i + ArUco detector. SIMULATION ONLY.

Then plan the pick with measured poses in another terminal (plan only; to execute, see docs/mtc.md):
  ros2 launch rb3_mtc mtc.launch.py task:=pick_place target_object:=red_cube use_sim_time:=true perception:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _inc(pkg, name, args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg), "launch", name)),
        launch_arguments=args.items())


def generate_launch_description():
    stack = _inc("rb3_moveit_config", "sim_moveit.launch.py",
                 {"rviz": LaunchConfiguration("rviz"), "headless": LaunchConfiguration("headless"),
                  "world": "rb3_pick_place.sdf"})
    vision = _inc("rb3_aruco", "aruco_sim.launch.py",
                  {"with_sim": "false", "rviz": "false", "headless": LaunchConfiguration("headless")})
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="MoveIt RViz"),
        DeclareLaunchArgument("headless", default_value="false"),
        stack, vision])
