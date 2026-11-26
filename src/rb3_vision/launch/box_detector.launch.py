"""Box detector on the overhead camera. Start the warehouse simulation first:
  ros2 launch rb3_sim sim.launch.py world:=warehouse
  ros2 launch rb3_vision box_detector.launch.py
It only reads camera topics and TF."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare("rb3_vision"), "config", "box_detector.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("config", default_value=config),
        Node(package="rb3_vision", executable="box_detector.py", name="box_detector", output="screen",
             parameters=[LaunchConfiguration("config"),
                         {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}]),
    ])
