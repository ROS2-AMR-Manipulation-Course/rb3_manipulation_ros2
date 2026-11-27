"""Gazebo Harmonic simulation of the RB3-1200. SIMULATION ONLY.

Starts gz sim, robot_state_publisher, the /clock bridge, spawns the robot and
loads joint_state_broadcaster then joint_trajectory_controller.
No real-robot driver is involved.

  ros2 launch rb3_sim sim.launch.py world:=empty|pick_place|conveyor|drawing|warehouse
Each world has its own defaults (config/worlds.yaml); any argument given on the command line overrides them.
`world` may also be an SDF file name in worlds/ or a full path.
"""
import math
import os
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
    Shutdown,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


DEFAULT_WORLD = "empty"
# arguments that default to "" = "take the value of the world preset"
PRESET_ARGS = ("world_name", "tool", "spawn_z", "suction", "suction_objects", "suction_config", "spawn_packages", "camera")


def read_world_name(path):
    world = ET.parse(path).getroot().find("world")
    if world is None or not world.get("name"):
        raise RuntimeError(f"no <world name=...> in {path}")
    return world.get("name")


def resolve_world(args, share):
    """Turns the launch arguments (strings, "" = not given) into the settings of this run. No ROS needed."""
    with open(os.path.join(share, "config", "worlds.yaml")) as f:
        presets = yaml.safe_load(f)["presets"]
    worlds_dir = os.path.join(share, "worlds")
    value = args.get("world") or DEFAULT_WORLD

    if value in presets:
        preset = presets[value]
        path = os.path.join(worlds_dir, preset["file"])
    else:
        path = value if "/" in value else os.path.join(worlds_dir, value)
        if not os.path.isfile(path):
            raise RuntimeError(f"unknown world '{value}': use one of {', '.join(presets)}, "
                               "an SDF file name in rb3_sim/worlds, or a full path")
        preset = None
    name = read_world_name(path)
    if preset is None:  # a file or path: it gets a preset's defaults if it holds the same Gazebo world
        preset = next((p for p in presets.values()
                       if read_world_name(os.path.join(worlds_dir, p["file"])) == name), {})

    def pick(key, default):
        return args[key] if args.get(key) else default

    suction = args.get("suction", "")
    objects = args.get("suction_objects", "")
    if suction == "false":
        objects = "none"
    elif not objects:
        wanted = suction == "true" or preset.get("suction", False)
        objects = preset.get("suction_objects", "") if wanted else "none"
        if not objects:
            if suction == "true":
                raise RuntimeError(f"world '{value}' has no suction objects: pass suction_objects:=name1,name2")
            objects = "none"

    has_conveyor = preset.get("conveyor", False)
    spawn_packages = pick("spawn_packages", "true" if has_conveyor else "false")
    if spawn_packages == "true" and not has_conveyor:
        raise RuntimeError(f"spawn_packages:=true needs the conveyor world, not '{value}'")
    camera_pose = preset.get("camera")
    camera = pick("camera", "true" if camera_pose else "false")
    if camera == "true" and not camera_pose:
        raise RuntimeError(f"camera:=true: world '{value}' has no camera preset")

    return {
        "world_path": path,
        "world_name": pick("world_name", name),
        "tool": pick("tool", preset.get("tool", "auto")),
        "spawn_z": pick("spawn_z", str(preset.get("spawn_z", 0.0))),
        "suction_objects": objects,
        "suction_config": pick("suction_config", os.path.join(
            share, "config", preset.get("suction_config", "pick_place_suction.yaml"))),
        "spawn_packages": spawn_packages == "true",
        "camera_pose": camera_pose if camera == "true" else None,
        "belt": preset.get("belt", False),
    }


def camera_nodes(share, pose, spawn_z):
    """Bridges the world's fixed RGB-D camera and publishes its TF (camera_link -> optical frame)."""
    def tf(parent, child, xyz, rpy):
        return Node(package="tf2_ros", executable="static_transform_publisher",
                    arguments=["--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]),
                               "--roll", str(rpy[0]), "--pitch", str(rpy[1]), "--yaw", str(rpy[2]),
                               "--frame-id", parent, "--child-frame-id", child],
                    parameters=[{"use_sim_time": True}])

    x, y, z, roll, pitch, yaw = pose
    return [
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="camera_bridge", output="screen",
             parameters=[{"config_file": os.path.join(share, "config", "camera_bridge.yaml"), "use_sim_time": True}]),
        Node(package="rb3_sim", executable="cloud_frame_fix.py", output="screen",
             parameters=[{"use_sim_time": True}]),
        tf("link0", "camera_link", (x, y, z - spawn_z), (roll, pitch, yaw)),
        tf("camera_link", "camera_color_optical_frame", (0, 0, 0), (-math.pi / 2, 0, -math.pi / 2)),
    ]


def launch_setup(context):
    sim_share = get_package_share_directory("rb3_sim")
    run = resolve_world({k: LaunchConfiguration(k).perform(context) for k in ("world", *PRESET_ARGS)}, sim_share)
    model_id = LaunchConfiguration("model_id")
    headless = LaunchConfiguration("headless")
    with_gripper = LaunchConfiguration("with_gripper")
    tool = run["tool"]
    suction_objects = run["suction_objects"]
    world = run["world_path"]
    gripper_on = tool == "two_finger" or (tool == "auto" and with_gripper.perform(context) == "true")
    # the suction node needs objects to know; "none" leaves it off
    vacuum_on = tool == "vacuum" and suction_objects != "none"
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
    # world_z_offset follows the real spawn height, whatever the yaml says.
    vacuum_node = Node(
        package="rb3_sim",
        executable="vacuum_node.py",
        output="screen",
        parameters=[run["suction_config"],
                    {"use_sim_time": True, "suction_objects": suction_objects,
                     "pose_topic": f"/world/{run['world_name']}/pose/info",
                     "world_z_offset": float(run["spawn_z"])}],
        condition=IfCondition(str(vacuum_on)),
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "rb3", "-z", run["spawn_z"]],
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

    actions = [
        # Launch configurations are shared with launch files included after this one (e.g. camera_sim.launch.py with
        # with_sim:=false reads spawn_z), so replace the "" placeholders with the values this simulation really uses.
        *[SetLaunchConfiguration(k, run[k]) for k in ("world_name", "tool", "spawn_z", "suction_objects")],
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
                             condition=IfCondition(str(gripper_on))),
    ]
    if run["spawn_packages"]:
        actions.append(Node(package="rb3_sim", executable="package_spawner.py", output="screen",
                            parameters=[{"use_sim_time": True, "world_name": run["world_name"],
                                         "interval": float(LaunchConfiguration("interval").perform(context))}]))
    if run["belt"]:  # starts stopped; ros2 service call /conveyor/set_running std_srvs/srv/SetBool "{data: true}"
        actions.append(Node(package="rb3_sim", executable="conveyor_node.py", output="screen",
                            # its timer must run before /clock arrives
                            parameters=[{"use_sim_time": False, "require_cell_stop": True}]))
        # SOFTWARE stop for this cell (/cell/stop); not an emergency stop
        actions.append(Node(package="rb3_sim", executable="cell_stop.py", output="screen",
                            parameters=[{"use_sim_time": False}]))
    if run["camera_pose"]:
        actions += camera_nodes(sim_share, run["camera_pose"], float(run["spawn_z"]))
    return actions


def generate_launch_description():
    def preset_arg(name, description, choices=None):
        extra = {"choices": ["", *choices]} if choices else {}
        return DeclareLaunchArgument(name, default_value="", description=description + " Empty: from the world preset.",
                                     **extra)

    return LaunchDescription([
        DeclareLaunchArgument("model_id", default_value="rb3_1200e", description="Model in rb3_description/robots."),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"],
                              description="true: gz server only (no window); false: open the Gazebo GUI."),
        DeclareLaunchArgument("world", default_value=DEFAULT_WORLD,
                              description="empty | pick_place | conveyor | drawing | warehouse (config/worlds.yaml), "
                                          "an SDF file name in rb3_sim/worlds, or a full path."),
        DeclareLaunchArgument("with_gripper", default_value="false", choices=["true", "false"],
                              description="Attach the PLACEHOLDER gripper (rb3_gripper) and load gripper_controller."),
        preset_arg("tool", "PLACEHOLDER tool. auto = two_finger if with_gripper:=true, else none.",
                   ["auto", "none", "two_finger", "vacuum", "marker"]),
        preset_arg("spawn_z", "Spawn height of link0 in the world (m)."),
        preset_arg("suction", "Software suction (needs tool vacuum).", ["true", "false"]),
        preset_arg("suction_objects", "Comma-separated models the suction may pick; none = no suction."),
        preset_arg("suction_config", "Parameter yaml with object.<name>.size for suction_objects."),
        preset_arg("world_name", "Name of the world inside the SDF (read from the file)."),
        preset_arg("spawn_packages", "Conveyor world: put cartons on the belt.", ["true", "false"]),
        DeclareLaunchArgument("interval", default_value="6.0", description="Conveyor world: seconds between cartons."),
        preset_arg("camera", "Bridge the world's fixed RGB-D camera.", ["true", "false"]),
        OpaqueFunction(function=launch_setup),
    ])
