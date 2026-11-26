"""Gazebo Harmonic simulation of the RB3-1200. SIMULATION ONLY.

Starts gz sim, robot_state_publisher, the /clock bridge, spawns the robot and
loads joint_state_broadcaster then joint_trajectory_controller.
No real-robot driver is involved.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model_id = LaunchConfiguration("model_id")
    headless = LaunchConfiguration("headless")
    world_arg = LaunchConfiguration("world")
    spawn_z = LaunchConfiguration("spawn_z")
    with_gripper = LaunchConfiguration("with_gripper")
    tool = LaunchConfiguration("tool")
    gripper_on = PythonExpression(
        ["'", tool, "' == 'two_finger' or ('", tool, "' == 'auto' and '", with_gripper, "' == 'true')"])

    suction_objects = LaunchConfiguration("suction_objects")
    # the suction node needs cubes to know; an empty list (conveyor world) leaves it off
    vacuum_on = PythonExpression(["'", tool, "' == 'vacuum' and '", suction_objects, "' != 'none'"])
    world_name = LaunchConfiguration("world_name")
    suction_config = LaunchConfiguration("suction_config")

    sim_share = get_package_share_directory("rb3_sim")
    worlds_dir = os.path.join(sim_share, "worlds")
    # "world:=rb3_pick_place.sdf" -> <rb3_sim share>/worlds/rb3_pick_place.sdf ; a path containing "/" is used as is.
    world = PythonExpression(
        ["'", world_arg, "' if '/' in '", world_arg, "' else '", worlds_dir, "/", world_arg, "'"]
    )
    desc_share = get_package_share_directory("rb3_description")
    # Directory that contains the "rb3_description" folder, so that
    # package://rb3_description/meshes/... resolves inside Gazebo.
    resource_path = os.path.dirname(desc_share)

    controllers_file = PathJoinSubstitution(
        [FindPackageShare("rb3_sim"), "config", "sim_controllers.yaml"]
    )
    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                PathJoinSubstitution(
                    [FindPackageShare("rb3_sim"), "urdf", "rb3_1200e_sim.urdf.xacro"]
                ),
                " model_id:=",
                model_id,
                " controllers_file:=",
                controllers_file,
                " with_gripper:=",
                with_gripper,
                " tool:=",
                tool,
                " suction_objects:=",
                suction_objects,
                " gripper_controllers_file:=",
                PathJoinSubstitution([FindPackageShare("rb3_gripper"), "config", "gripper_controller.yaml"]),
            ]
        ),
        value_type=str,
    )

    # gz is started directly (not via ros_gz_sim's gz_sim.launch.py) so the SIGINT -> SIGTERM -> SIGKILL
    # escalation can be given enough time; gz + gz_ros2_control can take longer than 5 s to stop.
    def gz_sim(extra_args, condition):
        return ExecuteProcess(
            cmd=["gz", "sim", *extra_args, "-r", "-v2", world],
            output="screen",
            sigterm_timeout="20",
            sigkill_timeout="20",
            on_exit=[Shutdown()],
            condition=condition,
        )

    gz_headless = gz_sim(["-s"], IfCondition(headless))
    gz_gui = gz_sim([], UnlessCondition(headless))

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )
    # PLACEHOLDER suction (simulation only): talks to Gazebo with gz-transport (pose/info and attach/detach).
    pose_topic = ["/world/", world_name, "/pose/info"]
    vacuum_node = Node(
        package="rb3_sim",
        executable="vacuum_node.py",
        output="screen",
        parameters=[suction_config,
                    {"use_sim_time": True, "suction_objects": suction_objects, "pose_topic": pose_topic}],
        condition=IfCondition(vacuum_on),
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "rb3", "-z", spawn_z],
        output="screen",
    )

    def spawner(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager",
                       "--controller-manager-timeout", "60"],
            output="screen",
        )

    jsb = spawner("joint_state_broadcaster")
    jtc = spawner("joint_trajectory_controller")
    gripper = spawner("gripper_controller")

    return LaunchDescription(
        [
            DeclareLaunchArgument("model_id", default_value="rb3_1200e",
                                  description="Model in rb3_description/robots."),
            DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"],
                                  description="true: gz server only (no window); false: open the Gazebo GUI."),
            DeclareLaunchArgument(
                "world",
                default_value="rb3_empty.sdf",
                description="World file name in rb3_sim/worlds (e.g. rb3_pick_place.sdf) or a full path."),
            DeclareLaunchArgument("with_gripper", default_value="false", choices=["true", "false"],
                                  description="Attach the PLACEHOLDER gripper (rb3_gripper) and load gripper_controller."),
            DeclareLaunchArgument("tool", default_value="auto",
                                  choices=["auto", "none", "two_finger", "vacuum", "marker"],
                                  description="PLACEHOLDER tool. auto = two_finger if with_gripper:=true, else none."),
            DeclareLaunchArgument("spawn_z", default_value="0.0",
                                  description="Spawn height of link0 in the world (m)."),
            DeclareLaunchArgument("suction_objects", default_value="cube_red,cube_blue,cube_yellow",
                                  description="Comma-separated object models the vacuum placeholder may pick; "
                                              "none = no suction node."),
            DeclareLaunchArgument("suction_config",
                                  default_value=os.path.join(sim_share, "config", "pick_place_suction.yaml"),
                                  description="Parameter yaml with object.<name>.size (and world_z_offset) for suction_objects."),
            DeclareLaunchArgument("world_name", default_value="rb3_pick_place",
                                  description="Name of the world inside the SDF (used for the suction pose topic)."),
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
            gz_headless,
            gz_gui,
            rsp,
            clock_bridge,
            vacuum_node,
            spawn,
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
            RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[jtc])),
            RegisterEventHandler(OnProcessExit(target_action=jtc, on_exit=[gripper]),
                                 condition=IfCondition(gripper_on)),
        ]
    )
