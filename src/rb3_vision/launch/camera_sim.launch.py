"""Simulated RealSense D435i in Gazebo, SIMULATION ONLY.

Wraps rb3_sim sim.launch.py (default world rb3_pick_place.sdf), spawns a world-fixed D435i model
(eye-to-hand, front-elevated, looking at the table), bridges the topics with realsense2_camera names
and publishes the static TFs link0 -> camera_link -> optical frames.

camera_mount:=world is implemented; tool (wrist) is reserved for later.
with_sim:=false adds only the camera to a simulation that is already running (e.g. rb3_moveit_config sim_moveit).
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    if LaunchConfiguration("camera_mount").perform(context) != "world":
        raise RuntimeError("camera_mount:=tool is not implemented yet; use camera_mount:=world")
    x, y, z, roll, pitch, yaw = (float(LaunchConfiguration(k).perform(context))
                                 for k in ("cam_x", "cam_y", "cam_z", "cam_roll", "cam_pitch", "cam_yaw"))
    spawn_z = float(LaunchConfiguration("spawn_z").perform(context))  # world -> link0 height
    pkg = get_package_share_directory("rb3_vision")
    model = os.path.join(pkg, "models", "d435i_sim", "model.sdf")

    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-file", model, "-name", "d435i", "-x", str(x), "-y", str(y), "-z", str(z),
                            "-R", str(roll), "-P", str(pitch), "-Y", str(yaw)])
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", name="camera_bridge", output="screen",
                  parameters=[{"config_file": os.path.join(get_package_share_directory("rb3_sim"), "config", "camera_bridge.yaml"),
                               "use_sim_time": True}])

    cloud_fix = Node(package="rb3_sim", executable="cloud_frame_fix.py", output="screen",
                     parameters=[{"use_sim_time": True}])

    def tf(parent, child, xyz, rpy):
        return Node(package="tf2_ros", executable="static_transform_publisher",
                    arguments=["--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]),
                               "--roll", str(rpy[0]), "--pitch", str(rpy[1]), "--yaw", str(rpy[2]),
                               "--frame-id", parent, "--child-frame-id", child],
                    parameters=[{"use_sim_time": True}])

    # world -> link0 is (0,0,spawn_z); camera pose in the world is given above.
    tfs = [
        tf("link0", "camera_link", (x, y, z - spawn_z), (roll, pitch, yaw)),
        # camera_link (x fwd, y left, z up) -> optical (z fwd, x right, y down)
        tf("camera_link", "camera_color_optical_frame", (0, 0, 0), (-math.pi / 2, 0, -math.pi / 2)),
    ]
    rviz = Node(package="rviz2", executable="rviz2", output="log",
                arguments=["-d", os.path.join(pkg, "rviz", "camera.rviz")],
                parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz")))
    return [spawn, bridge, cloud_fix, *tfs, rviz]


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("rb3_sim"), "launch", "sim.launch.py")),
        launch_arguments={"headless": LaunchConfiguration("headless"), "world": LaunchConfiguration("world"),
                          "world_name": LaunchConfiguration("world_name"), "tool": LaunchConfiguration("tool"),
                          "spawn_z": LaunchConfiguration("spawn_z")}.items(),
        condition=IfCondition(LaunchConfiguration("with_sim")))
    args = [
        DeclareLaunchArgument("with_sim", default_value="true", choices=["true", "false"],
                              description="true: also start rb3_sim; false: camera only, into a running sim."),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("world", default_value="rb3_pick_place.sdf"),
        DeclareLaunchArgument("world_name", default_value="", description="Empty: read from the world file."),
        DeclareLaunchArgument("tool", default_value="vacuum"),
        DeclareLaunchArgument("spawn_z", default_value="0.0"),
        DeclareLaunchArgument("camera_mount", default_value="world", choices=["world", "tool"]),
        # front-elevated, looking at the table (table top z~0.40, cubes at x~0.45): 0.8 m ahead, 0.8 m up (~0.5 m from the cubes
        # so 4.5 cm ArUco markers are big enough),
        # pitched ~53 deg down toward the robot. PLACEHOLDER pose.
        DeclareLaunchArgument("cam_x", default_value="0.8"),
        DeclareLaunchArgument("cam_y", default_value="0.0"),
        DeclareLaunchArgument("cam_z", default_value="0.8"),
        DeclareLaunchArgument("cam_roll", default_value="0.0"),
        DeclareLaunchArgument("cam_pitch", default_value="0.927"),
        DeclareLaunchArgument("cam_yaw", default_value=str(math.pi)),
    ]
    return LaunchDescription([*args, sim, OpaqueFunction(function=_setup)])
