"""Warehouse cell in Gazebo (rb3_sim warehouse.launch.py suction:=true: robot on the pedestal, placeholder vacuum tool,
software suction) + MoveIt move_group for the same robot. SIMULATION ONLY. Does not move the robot.
  ros2 launch rb3_vacuum_mtc warehouse_moveit.launch.py [model_id:=rb3_1200e_u] [headless:=true] [rviz:=false]
Then, in another terminal:  ros2 launch rb3_vacuum_mtc vacuum_mtc.launch.py task:=pick_place target_object:=pkg_l1 use_sim_time:=true
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def vacuum_moveit_config(model_id):
    """MoveIt config of the RB3 with the placeholder vacuum tool (same files as rb3_moveit_config move_group.launch.py
    tool:=vacuum, but with a selectable arm model)."""
    return (
        MoveItConfigsBuilder("rb3", package_name="rb3_moveit_config")
        .robot_description(file_path="config/rb3.urdf.xacro",
                           mappings={"model_id": model_id, "tool": "vacuum", "use_fake_hardware": "true"})
        .robot_description_semantic(file_path="config/rb3_vacuum.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers_arm_only.yaml")
        .planning_scene_monitor(publish_robot_description=False, publish_robot_description_semantic=True)
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )


def launch_setup(context):
    mc = vacuum_moveit_config(LaunchConfiguration("model_id").perform(context))
    move_group = Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                      parameters=[mc.to_dict(), {"capabilities": "move_group/ExecuteTaskSolutionCapability"},
                                  {"use_sim_time": True}])
    rviz = Node(package="rviz2", executable="rviz2", output="log",
                arguments=["-d", PathJoinSubstitution([FindPackageShare("rb3_moveit_config"), "config", "moveit.rviz"])],
                parameters=[mc.robot_description, mc.robot_description_semantic, mc.robot_description_kinematics,
                            mc.planning_pipelines, mc.joint_limits, {"use_sim_time": True}],
                condition=IfCondition(LaunchConfiguration("rviz")))
    return [move_group, rviz]


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("rb3_sim"), "launch", "warehouse.launch.py"])),
        launch_arguments={"model_id": LaunchConfiguration("model_id"), "headless": LaunchConfiguration("headless"),
                          "suction": "true"}.items())
    return LaunchDescription([
        DeclareLaunchArgument("model_id", default_value="rb3_1200e", choices=["rb3_1200e", "rb3_1200e_u"]),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        sim,
        OpaqueFunction(function=launch_setup),
    ])
