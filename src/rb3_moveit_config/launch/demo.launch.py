"""MoveIt + FAKE hardware (rb3_control fake.launch.py, mock_components). No real driver."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    def include(pkg, name, args=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(pkg), "launch", name])),
            launch_arguments=(args or {}).items(),
        )

    rviz = LaunchConfiguration("rviz")
    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("tool", default_value="two_finger",
                                  choices=["none", "two_finger", "vacuum", "marker"],
                                  description="PLACEHOLDER tool (rb3_gripper)."),
            DeclareLaunchArgument("kinematics", default_value="kdl", choices=["kdl", "pick_ik"]),
            # Fake mode has no world frame in TF (the Gazebo description provides world -> base_mount -> link0).
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=["--frame-id", "world", "--child-frame-id", "link0"],
                output="log",
            ),
            # fake.launch.py declares its own "rviz" argument; launch arguments are global, so scope the include
            # and force it off here (RViz is started once, by move_group.launch.py, with the MoveIt config).
            GroupAction([include("rb3_control", "fake.launch.py", {"rviz": "false", "tool": LaunchConfiguration("tool")})], scoped=True),
            include("rb3_moveit_config", "move_group.launch.py", {"rviz": rviz, "use_sim_time": "false", "kinematics": LaunchConfiguration("kinematics"),
                                                "tool": LaunchConfiguration("tool")}),
        ]
    )
