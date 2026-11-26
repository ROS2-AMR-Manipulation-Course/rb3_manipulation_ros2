"""Mini production line: roller conveyor and carton spawner, RB3 with the vacuum tool. SIMULATION ONLY.

Short for:  ros2 launch rb3_sim sim.launch.py world:=conveyor
Every sim.launch.py argument can be passed through (headless, tool, ...).
  ros2 launch rb3_sim conveyor.launch.py headless:=true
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
        launch_arguments={"world": LaunchConfiguration("world", default="conveyor")}.items())])
