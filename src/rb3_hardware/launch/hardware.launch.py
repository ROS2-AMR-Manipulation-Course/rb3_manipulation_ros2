"""
RB3-1200 through the rb3_hardware driver (GUARDED).

NOT to be started by automated tools. A human runs this, with the e-stop in reach.

Guards (all enforced before any node starts):
  * robot_ip has NO default and must be a plain IPv4 address.
  * confirm_hardware:=true is required (unless use_fake_hardware:=true).
  * cb_simulation defaults to true (control-box software simulation). Real mode needs
    cb_simulation:=false AND confirm_hardware:=true.
  * speed_scaling is capped at 0.1 unless allow_high_speed:=true.
With use_fake_hardware:=true the xacro selects mock_components and nothing touches the network
(robot_ip is still required so the same launch graph is exercised).
"""
import ipaddress

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _bool(value, name):
    v = str(value).strip().lower()
    if v not in ('true', 'false'):
        raise RuntimeError(
            f"[rb3_hardware] argument '{name}' must be true or false, got '{value}'")
    return v == 'true'


def _setup(context):
    robot_ip = LaunchConfiguration('robot_ip').perform(context).strip()
    model_id = LaunchConfiguration('model_id').perform(context)
    fake = _bool(LaunchConfiguration('use_fake_hardware').perform(context), 'use_fake_hardware')
    cb_sim = _bool(LaunchConfiguration('cb_simulation').perform(context), 'cb_simulation')
    confirm = _bool(LaunchConfiguration('confirm_hardware').perform(context), 'confirm_hardware')
    allow_high = _bool(
        LaunchConfiguration('allow_high_speed').perform(context), 'allow_high_speed')
    use_rviz = LaunchConfiguration('rviz').perform(context)
    try:
        speed = float(LaunchConfiguration('speed_scaling').perform(context))
    except ValueError:
        raise RuntimeError('[rb3_hardware] speed_scaling must be a number in (0, 1]')

    try:
        ipaddress.IPv4Address(robot_ip)
    except ValueError:
        raise RuntimeError(
            f"[rb3_hardware] robot_ip '{robot_ip}' is not a valid IPv4 address")
    if not 0.0 < speed <= 1.0:
        raise RuntimeError('[rb3_hardware] speed_scaling must be in (0, 1]')
    if speed > 0.1 and not allow_high:
        raise RuntimeError('[rb3_hardware] speed_scaling > 0.1 needs allow_high_speed:=true')
    if not fake and not confirm:
        raise RuntimeError(
            '[rb3_hardware] refusing to start the real driver: pass confirm_hardware:=true after '
            'checking e-stop, clear workspace and low speed bar (see docs/hardware_bringup.md)')

    if fake:
        mode = 'FAKE (mock_components)'
    else:
        mode = 'CONTROL-BOX SIMULATION' if cb_sim else 'REAL ROBOT'
    controllers_file = 'controllers_fake.yaml' if fake else 'controllers_hw.yaml'

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            PathJoinSubstitution(
                [FindPackageShare('rb3_description'), 'robots', f'{model_id}.urdf.xacro']),
            f' robot_ip:={robot_ip}',
            f" cb_simulation:={'true' if cb_sim else 'false'}",
            f" use_fake_hardware:={'true' if fake else 'false'}",
            f' speed_bar:={speed}',
        ]),
        value_type=str,
    )
    controllers = PathJoinSubstitution(
        [FindPackageShare('rb3_control'), 'config', controllers_file])

    def spawner(name):
        return Node(
            package='controller_manager', executable='spawner',
            arguments=[name, '--controller-manager', '/controller_manager',
                       '--controller-manager-timeout', '60'],
            output='screen')

    return [
        LogInfo(msg=f'[rb3_hardware] mode: {mode}, robot_ip: {robot_ip}, model: {model_id}, '
                    f'speed_scaling: {speed}, controllers: {controllers_file}'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[{'robot_description': robot_description}]),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers],
             remappings=[('~/robot_description', '/robot_description')],
             output='screen', on_exit=Shutdown()),
        spawner('joint_state_broadcaster'),
        spawner('joint_trajectory_controller'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution(
                 [FindPackageShare('rb3_description'), 'rviz', 'display.rviz'])],
             condition=IfCondition(use_rviz), output='log'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_ip', description='Controller IPv4 address. REQUIRED, no default.'),
        DeclareLaunchArgument('model_id', default_value='rb3_1200e',
                              choices=['rb3_1200e', 'rb3_1200e_u'],
                              description='Exact model; confirm on the controller.'),
        DeclareLaunchArgument('confirm_hardware', default_value='false',
                              description='Must be true to start the real driver.'),
        DeclareLaunchArgument('cb_simulation', default_value='true',
                              description='true = control-box software simulation, '
                                          'false = REAL robot.'),
        DeclareLaunchArgument('use_fake_hardware', default_value='false',
                              description='true = mock_components, no network.'),
        DeclareLaunchArgument('speed_scaling', default_value='0.1',
                              description='Control-box speed bar set by the driver at '
                                          'connection (rb3_hardware driver).'),
        DeclareLaunchArgument('allow_high_speed', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=_setup),
    ])
