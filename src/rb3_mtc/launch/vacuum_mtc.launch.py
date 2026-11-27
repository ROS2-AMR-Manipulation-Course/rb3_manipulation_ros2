"""Plans (and optionally executes) the vacuum pick-and-place with MTC. Needs a running move_group:
  ros2 launch rb3_moveit_config sim_moveit.launch.py world:=warehouse tool:=vacuum suction:=true   (Gazebo + move_group)
  ros2 launch rb3_moveit_config demo.launch.py tool:=vacuum               (fake hardware, no suction: use suction:=false)
Examples (SIMULATION / FAKE HARDWARE ONLY):
  ros2 launch rb3_mtc vacuum_mtc.launch.py task:=pick_place target_object:=pkg_l1 use_sim_time:=true
  ros2 launch rb3_mtc vacuum_mtc.launch.py task:=pick_place_all execute:=true use_sim_time:=true
  ros2 launch rb3_mtc vacuum_mtc.launch.py task:=pick_from_vision use_sim_time:=true       # camera data; add execute:=true in Gazebo only
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from rb3_moveit_config.moveit_config import rb3_moveit_configs


def launch_setup(context):
    mc = rb3_moveit_configs(tool="vacuum", model_id=LaunchConfiguration("model_id").perform(context))
    boolean = lambda n: ParameterValue(LaunchConfiguration(n), value_type=bool)  # noqa: E731
    return [Node(
        package="rb3_mtc", executable="vacuum_mtc_node", name="vacuum_mtc", output="screen",
        arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
        parameters=[
            mc.to_dict(),
            PathJoinSubstitution([FindPackageShare("rb3_sim"), "config", "warehouse_scene.yaml"]),
            PathJoinSubstitution([FindPackageShare("rb3_mtc"), "config", "vacuum_task.yaml"]),
            LaunchConfiguration("overrides"),
            {"use_sim_time": boolean("use_sim_time"), "task": LaunchConfiguration("task"),
             "target_object": LaunchConfiguration("target_object"), "zone": LaunchConfiguration("zone"),
             "execute": boolean("execute"), "suction": boolean("suction"), "keep_alive": boolean("keep_alive")},
        ])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("task", default_value="pick_place", description="pick_place | pick_place_all | pick_from_vision (needs pick_zone.launch.py; execute in Gazebo only)"),
        DeclareLaunchArgument("target_object", default_value="pkg_l1"),
        DeclareLaunchArgument("zone", default_value="", description="A|B|C|D; empty = by package size (small A, medium B, large C)"),
        DeclareLaunchArgument("model_id", default_value="rb3_1200e", choices=["rb3_1200e", "rb3_1200e_u"]),
        DeclareLaunchArgument("execute", default_value="false", description="true: execute through move_group (simulation only)"),
        DeclareLaunchArgument("suction", default_value="true", description="false: skip /vacuum/set_suction (fake hardware)"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("keep_alive", default_value="false"),
        DeclareLaunchArgument("log_level", default_value="info", description="debug prints why a plan is rejected"),
        DeclareLaunchArgument("overrides", default_value=PathJoinSubstitution([FindPackageShare("rb3_mtc"), "config", "no_overrides.yaml"])),
        OpaqueFunction(function=launch_setup),
    ])
