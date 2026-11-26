"""RB3 warehouse sorting cell in Gazebo Harmonic. SIMULATION ONLY (no MoveIt, no motion).

Wraps sim.launch.py with the warehouse world, puts the robot on the pedestal (spawn_z = 0.20 m) and bridges the fixed
overhead RGB-D camera (ROS topics /camera/...). suction:=true adds the software suction for the packages.
  ros2 launch rb3_sim warehouse.launch.py                       # rb3_1200e, GUI
  ros2 launch rb3_sim warehouse.launch.py model_id:=rb3_1200e_u headless:=true suction:=true
  ros2 service call /vacuum/set_suction std_srvs/srv/SetBool "{data: true}"       # needs suction:=true
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

PED_H = 0.20
CAM = (0.0, 0.70, 1.95, 0.0, math.pi / 2, math.pi / 2)   # world pose of the camera (matches the world SDF)


def generate_launch_description():
    share = get_package_share_directory("rb3_sim")
    # without suction: true there are no suction joints and no vacuum node ("none")
    suction_objects = PythonExpression(
        ["'", LaunchConfiguration("suction_objects"), "' if '", LaunchConfiguration("suction"), "' == 'true' else 'none'"])

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim.launch.py")),
        launch_arguments={"headless": LaunchConfiguration("headless"), "world": LaunchConfiguration("world"),
                          "world_name": "warehouse_sorting", "model_id": LaunchConfiguration("model_id"),
                          "tool": LaunchConfiguration("tool"), "suction_objects": suction_objects,
                          "suction_config": os.path.join(share, "config", "warehouse_scene.yaml"),
                          "spawn_z": str(PED_H)}.items())

    def tf(parent, child, xyz, rpy):
        return Node(package="tf2_ros", executable="static_transform_publisher",
                    arguments=["--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]),
                               "--roll", str(rpy[0]), "--pitch", str(rpy[1]), "--yaw", str(rpy[2]),
                               "--frame-id", parent, "--child-frame-id", child],
                    parameters=[{"use_sim_time": True}])

    x, y, z, r, p, yw = CAM
    camera_nodes = [
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="camera_bridge", output="screen",
             parameters=[{"config_file": os.path.join(share, "config", "camera_bridge.yaml"), "use_sim_time": True}],
             condition=IfCondition(LaunchConfiguration("camera"))),
        Node(package="rb3_sim", executable="cloud_frame_fix.py", output="screen",
             parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("camera"))),
        tf("link0", "camera_link", (x, y, z - PED_H), (r, p, yw)),
        tf("camera_link", "camera_color_optical_frame", (0, 0, 0), (-math.pi / 2, 0, -math.pi / 2)),
    ]
    return LaunchDescription([
        DeclareLaunchArgument("model_id", default_value="rb3_1200e", choices=["rb3_1200e", "rb3_1200e_u"],
                              description="Robot model in rb3_description."),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("world", default_value=os.path.join(share, "worlds", "warehouse_sorting.sdf"),
                              description="World SDF (full path). Default: the warehouse sorting cell."),
        DeclareLaunchArgument("tool", default_value="vacuum", choices=["none", "vacuum"],
                              description="PLACEHOLDER 4-cup vacuum tool (rb3_gripper) or none. Replace with your gripper later."),
        DeclareLaunchArgument("camera", default_value="true", choices=["true", "false"],
                              description="Bridge the overhead RGB-D camera to ROS."),
        DeclareLaunchArgument("suction", default_value="false", choices=["true", "false"],
                              description="Software suction for the packages (/vacuum/set_suction); needs tool:=vacuum."),
        DeclareLaunchArgument("suction_objects", default_value="pkg_s1,pkg_m1,pkg_l1,pkg_s2",
                              description="Comma separated package models the suction may pick (used with suction:=true)."),
        sim,
        *camera_nodes,
    ])
