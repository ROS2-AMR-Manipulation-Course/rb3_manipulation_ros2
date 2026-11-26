"""Warehouse cell with the placeholder vacuum tool and software suction. SIMULATION ONLY, no MoveIt, no motion.

Like warehouse.launch.py, but the robot description adds one Gazebo DetachableJoint per suction package
(urdf/warehouse_sim.urdf.xacro) and warehouse_vacuum_node.py serves /vacuum/set_suction for those boxes.
rb3_sim's own files are used unchanged (its xacro is included, its controllers file is reused).
  ros2 launch rb3_warehouse warehouse_vacuum.launch.py [model_id:=rb3_1200e_u] [headless:=true]
  ros2 service call /vacuum/set_suction std_srvs/srv/SetBool "{data: true}"
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable,
                            Shutdown)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

PED_H = 0.20
CAM = (0.0, 0.70, 1.95, 0.0, math.pi / 2, math.pi / 2)


def generate_launch_description():
    share = get_package_share_directory("rb3_warehouse")
    vision = get_package_share_directory("rb3_vision")
    resource_path = os.path.dirname(get_package_share_directory("rb3_description"))
    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    objects = LaunchConfiguration("suction_objects")

    robot_description = ParameterValue(Command([
        FindExecutable(name="xacro"), " ", os.path.join(share, "urdf", "warehouse_sim.urdf.xacro"),
        " model_id:=", LaunchConfiguration("model_id"),
        " controllers_file:=", PathJoinSubstitution([FindPackageShare("rb3_sim"), "config", "sim_controllers.yaml"]),
        " tool:=vacuum suction_objects:=none warehouse_suction_objects:=", objects]), value_type=str)

    def gz(extra, cond):
        return ExecuteProcess(cmd=["gz", "sim", *extra, "-r", "-v2", world], output="screen", sigterm_timeout="20",
                              sigkill_timeout="20", on_exit=[Shutdown()], condition=cond)

    def spawner(name):
        return Node(package="controller_manager", executable="spawner", output="screen",
                    arguments=[name, "--controller-manager", "/controller_manager", "--controller-manager-timeout", "60"])

    def tf(parent, child, xyz, rpy):
        return Node(package="tf2_ros", executable="static_transform_publisher",
                    arguments=["--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]), "--roll", str(rpy[0]),
                               "--pitch", str(rpy[1]), "--yaw", str(rpy[2]), "--frame-id", parent,
                               "--child-frame-id", child], parameters=[{"use_sim_time": True}])

    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "robot_description", "-name", "rb3", "-z", str(PED_H)])
    jsb, jtc = spawner("joint_state_broadcaster"), spawner("joint_trajectory_controller")
    x, y, z, r, p, yw = CAM
    cam = LaunchConfiguration("camera")
    return LaunchDescription([
        DeclareLaunchArgument("model_id", default_value="rb3_1200e", choices=["rb3_1200e", "rb3_1200e_u"]),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("world", default_value=os.path.join(share, "worlds", "warehouse_sorting.sdf")),
        DeclareLaunchArgument("camera", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("suction_objects", default_value="pkg_s1,pkg_m1,pkg_l1,pkg_s2",
                              description="Comma separated package models the suction may pick (max 8)."),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
        gz(["-s"], IfCondition(headless)), gz([], UnlessCondition(headless)),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]),
        Node(package="rb3_warehouse", executable="warehouse_vacuum_node.py", output="screen",
             parameters=[os.path.join(share, "config", "warehouse_scene.yaml"),
                         {"use_sim_time": True, "suction_objects": objects,
                          "pose_topic": "/world/warehouse_sorting/pose/info"}]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[jtc])),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="camera_bridge", output="screen",
             parameters=[{"config_file": os.path.join(vision, "config", "camera_bridge.yaml"), "use_sim_time": True}],
             condition=IfCondition(cam)),
        tf("link0", "camera_link", (x, y, z - PED_H), (r, p, yw)),
        tf("camera_link", "camera_color_optical_frame", (0, 0, 0), (-math.pi / 2, 0, -math.pi / 2)),
    ])
