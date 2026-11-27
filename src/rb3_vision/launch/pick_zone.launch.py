"""Box detector plus the pick-zone belt stopper. Start the warehouse simulation first. SIMULATION ONLY.
  ros2 launch rb3_sim sim.launch.py world:=warehouse
  ros2 launch rb3_vision pick_zone.launch.py
  ros2 service call /pick_zone/set_enabled std_srvs/srv/SetBool "{data: true}"     # nothing moves before this"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("rb3_vision")
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([share, "launch", "box_detector.launch.py"]))),
        Node(package="rb3_vision", executable="pick_zone_stopper.py", name="pick_zone_stopper", output="screen",
             parameters=[PathJoinSubstitution([share, "config", "box_detector.yaml"])]),
    ])
