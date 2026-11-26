"""Simulated D435i (rb3_vision) + ArUco detector, SIMULATION ONLY.

detector_only:=true starts just the detector (for the real camera: set image/camera_info topics if they differ).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("rb3_vision"), "launch", "camera_sim.launch.py")),
        launch_arguments={"headless": LaunchConfiguration("headless"), "rviz": LaunchConfiguration("rviz"),
                          "with_sim": LaunchConfiguration("with_sim")}.items(),
        condition=UnlessCondition(LaunchConfiguration("detector_only")))
    detector = Node(
        package="rb3_aruco", executable="aruco_detector", name="aruco_detector", output="screen",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time"),
                     "marker_length": LaunchConfiguration("marker_length"),
                     "dictionary": LaunchConfiguration("dictionary"),
                     "image_topic": LaunchConfiguration("image_topic"),
                     "camera_info_topic": LaunchConfiguration("camera_info_topic"),
                     "target_frame": LaunchConfiguration("target_frame")}])
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("detector_only", default_value="false"),
        DeclareLaunchArgument("with_sim", default_value="true", description="false: camera only, into a running sim."),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        # 0.05 m plate * 400/440 px: the black square is 0.04545 m (see make_markers --margin 20)
        DeclareLaunchArgument("marker_length", default_value="0.04545"),
        DeclareLaunchArgument("dictionary", default_value="DICT_4X4_50"),
        DeclareLaunchArgument("image_topic", default_value="/camera/color/image_raw"),
        DeclareLaunchArgument("camera_info_topic", default_value="/camera/color/camera_info"),
        DeclareLaunchArgument("target_frame", default_value="link0"),
        cam, detector])
