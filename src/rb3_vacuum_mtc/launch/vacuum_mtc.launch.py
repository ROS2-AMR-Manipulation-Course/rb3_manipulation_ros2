"""Plans (and optionally executes) the vacuum pick-and-place with MTC. Needs a running move_group:
  ros2 launch rb3_vacuum_mtc warehouse_moveit.launch.py                  (Gazebo + suction + move_group)
  ros2 launch rb3_moveit_config demo.launch.py tool:=vacuum               (fake hardware, no suction: use suction:=false)
Examples (SIMULATION / FAKE HARDWARE ONLY):
  ros2 launch rb3_vacuum_mtc vacuum_mtc.launch.py task:=pick_place target_object:=pkg_l1 use_sim_time:=true
  ros2 launch rb3_vacuum_mtc vacuum_mtc.launch.py task:=pick_place_all execute:=true use_sim_time:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context):
    mc = (
        MoveItConfigsBuilder("rb3", package_name="rb3_moveit_config")
        .robot_description(file_path="config/rb3.urdf.xacro",
                           mappings={"model_id": LaunchConfiguration("model_id").perform(context), "tool": "vacuum",
                                     "use_fake_hardware": "true"})
        .robot_description_semantic(file_path="config/rb3_vacuum.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers_arm_only.yaml")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )
    boolean = lambda n: ParameterValue(LaunchConfiguration(n), value_type=bool)  # noqa: E731
    return [Node(
        package="rb3_vacuum_mtc", executable="vacuum_mtc_node", name="vacuum_mtc", output="screen",
        arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
        parameters=[
            mc.to_dict(),
            PathJoinSubstitution([FindPackageShare("rb3_warehouse"), "config", "warehouse_scene.yaml"]),
            PathJoinSubstitution([FindPackageShare("rb3_vacuum_mtc"), "config", "vacuum_task.yaml"]),
            LaunchConfiguration("overrides"),
            {"use_sim_time": boolean("use_sim_time"), "task": LaunchConfiguration("task"),
             "target_object": LaunchConfiguration("target_object"), "zone": LaunchConfiguration("zone"),
             "execute": boolean("execute"), "suction": boolean("suction"), "keep_alive": boolean("keep_alive")},
        ])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("task", default_value="pick_place", description="pick_place | pick_place_all"),
        DeclareLaunchArgument("target_object", default_value="pkg_l1"),
        DeclareLaunchArgument("zone", default_value="", description="A|B|C|D; empty = by package size (small A, medium B, large C)"),
        DeclareLaunchArgument("model_id", default_value="rb3_1200e", choices=["rb3_1200e", "rb3_1200e_u"]),
        DeclareLaunchArgument("execute", default_value="false", description="true: execute through move_group (simulation only)"),
        DeclareLaunchArgument("suction", default_value="true", description="false: skip /vacuum/set_suction (fake hardware)"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("keep_alive", default_value="false"),
        DeclareLaunchArgument("log_level", default_value="info", description="debug prints why a plan is rejected"),
        DeclareLaunchArgument("overrides", default_value=PathJoinSubstitution([FindPackageShare("rb3_vacuum_mtc"), "config", "no_overrides.yaml"])),
        OpaqueFunction(function=launch_setup),
    ])
