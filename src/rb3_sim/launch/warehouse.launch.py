"""Warehouse sorting cell: RB3 on the pedestal, vacuum tool, overhead RGB-D camera (suction:=true adds package suction). SIMULATION ONLY.

Short for:  ros2 launch rb3_sim sim.launch.py world:=warehouse
Every sim.launch.py argument can be passed through (headless, tool, ...).
  ros2 launch rb3_sim warehouse.launch.py headless:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim = os.path.join(get_package_share_directory("rb3_sim"), "launch", "sim.launch.py")
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim),
        launch_arguments={"world": LaunchConfiguration("world", default="warehouse")}.items())])
