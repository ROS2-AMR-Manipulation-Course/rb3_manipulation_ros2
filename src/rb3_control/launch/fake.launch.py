"""RB3-1200 with FAKE hardware (mock_components): ros2_control + joint_state_broadcaster +
joint_trajectory_controller (+ optional RViz). No real driver, no network, no robot.

The robot description is the upstream xacro with use_fake_hardware:=true, so the
ros2_control block uses mock_components/GenericSystem and never the rbpodo plugin.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import (
    PythonExpression,
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model_id = LaunchConfiguration("model_id")
    use_rviz = LaunchConfiguration("rviz")
    with_gripper = LaunchConfiguration("with_gripper")
    tool = LaunchConfiguration("tool")
    # the two-finger gripper (the only tool with a controller) is on when tool:=two_finger or
    # tool:=auto together with with_gripper:=true
    gripper_on = PythonExpression(
        ["'", tool, "' == 'two_finger' or ('", tool, "' == 'auto' and '", with_gripper, "' == 'true')"])

    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                PathJoinSubstitution([FindPackageShare("rb3_gripper"), "urdf", "rb3_fake.urdf.xacro"]),
                " model_id:=", model_id,
                " with_gripper:=", with_gripper,
                " tool:=", tool,
                " use_fake_hardware:=true",  # hard-wired: this launch file can never use the real driver
            ]
        ),
        value_type=str,
    )
    controllers = PathJoinSubstitution(
        [FindPackageShare("rb3_control"), "config", "controllers_fake.yaml"]
    )
    gripper_controllers = PathJoinSubstitution(
        [FindPackageShare("rb3_gripper"), "config", "gripper_controller.yaml"]
    )

    def spawner(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager",
                       "--controller-manager-timeout", "60"],
            output="screen",
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument("model_id", default_value="rb3_1200e",
                                  description="Model in rb3_description/robots."),
            DeclareLaunchArgument("with_gripper", default_value="false", choices=["true", "false"],
                                  description="Add the PLACEHOLDER gripper (rb3_gripper) with a mock gripper_controller."),
            DeclareLaunchArgument("tool", default_value="auto",
                                  choices=["auto", "none", "two_finger", "vacuum", "marker"],
                                  description="PLACEHOLDER tool. auto = two_finger if with_gripper:=true, else none."),
            DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"],
                                  description="Start RViz (rb3_description config)."),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=[controllers, gripper_controllers],
                remappings=[("~/robot_description", "/robot_description")],
                output="screen",
                on_exit=Shutdown(),
            ),
            spawner("joint_state_broadcaster"),
            spawner("joint_trajectory_controller"),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["gripper_controller", "--controller-manager", "/controller_manager",
                           "--controller-manager-timeout", "60"],
                output="screen",
                condition=IfCondition(gripper_on),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", PathJoinSubstitution(
                    [FindPackageShare("rb3_description"), "rviz", "display.rviz"])],
                condition=IfCondition(use_rviz),
                output="log",
            ),
        ]
    )
