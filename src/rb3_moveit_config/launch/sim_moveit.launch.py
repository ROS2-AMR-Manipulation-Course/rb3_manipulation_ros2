"""MoveIt + Gazebo Harmonic simulation (rb3_sim). Simulation only.

`world` takes the presets of rb3_sim sim.launch.py. This launch's `tool` (default two_finger) overrides the preset's tool.
Warehouse cell for the vacuum pick-and-place (rb3_mtc vacuum_mtc.launch.py):
  ros2 launch rb3_moveit_config sim_moveit.launch.py world:=warehouse tool:=vacuum suction:=true rviz:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    def include(pkg, name, args=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(pkg), "launch", name])),
            launch_arguments=(args or {}).items(),
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("world", default_value="rb3_empty.sdf"),
            DeclareLaunchArgument("tool", default_value="two_finger",
                                  choices=["none", "two_finger", "vacuum", "marker"],
                                  description="PLACEHOLDER tool (rb3_gripper)."),
            DeclareLaunchArgument("model_id", default_value="rb3_1200e", choices=["rb3_1200e", "rb3_1200e_u"]),
            DeclareLaunchArgument("suction", default_value="", choices=["", "true", "false"],
                                  description="Software suction (tool:=vacuum). Empty: the world preset decides."),
            include("rb3_sim", "sim.launch.py",
                    {"headless": LaunchConfiguration("headless"), "world": LaunchConfiguration("world"),
                     "tool": LaunchConfiguration("tool"), "model_id": LaunchConfiguration("model_id"),
                     "suction": LaunchConfiguration("suction")}),
            include("rb3_moveit_config", "move_group.launch.py",
                    {"rviz": LaunchConfiguration("rviz"), "use_sim_time": "true",
                     "tool": LaunchConfiguration("tool"), "model_id": LaunchConfiguration("model_id")}),
        ]
    )
