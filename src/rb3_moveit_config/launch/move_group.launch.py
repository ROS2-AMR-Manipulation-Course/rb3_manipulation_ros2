"""move_group (+ optional RViz MotionPlanning) for the RB3. Planning only: it does not start any controllers.
Use demo.launch.py (fake hardware) or sim_moveit.launch.py (Gazebo) for a complete setup."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context):
    use_sim_time = LaunchConfiguration("use_sim_time")
    model_id = LaunchConfiguration("model_id").perform(context)
    kin = LaunchConfiguration("kinematics").perform(context)
    tool = LaunchConfiguration("tool").perform(context)
    # per-tool semantic description (collision matrix, groups) and controller list; the two-finger
    # files keep their original names
    suffix = "" if tool == "two_finger" else f"_{tool}"
    controllers_file = ("config/moveit_controllers.yaml" if tool == "two_finger"
                        else "config/moveit_controllers_arm_only.yaml")
    kinematics_file = "config/kinematics_pick_ik.yaml" if kin == "pick_ik" else "config/kinematics.yaml"
    moveit_config = (
        MoveItConfigsBuilder("rb3", package_name="rb3_moveit_config")
        .robot_description(
            file_path="config/rb3.urdf.xacro",
            mappings={"model_id": model_id, "tool": tool, "use_fake_hardware": "true"},
        )
        .robot_description_semantic(file_path=f"config/rb3{suffix}.srdf")
        .robot_description_kinematics(file_path=kinematics_file)
        .joint_limits(file_path="config/joint_limits.yaml")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .trajectory_execution(file_path=controllers_file)
        # robot_state_publisher (fake.launch.py / sim.launch.py) is the only publisher of /robot_description:
        # a second publisher would let Gazebo spawn the wrong description.
        .planning_scene_monitor(publish_robot_description=False, publish_robot_description_semantic=True)
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            # lets MTC execute solutions (Task::execute); harmless when MTC is not used
            {"capabilities": "move_group/ExecuteTaskSolutionCapability"},
            {"use_sim_time": use_sim_time},
        ],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", PathJoinSubstitution([FindPackageShare("rb3_moveit_config"), "config", "moveit.rviz"])],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {"use_sim_time": use_sim_time},
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    return [move_group, rviz]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("model_id", default_value="rb3_1200e", choices=["rb3_1200e", "rb3_1200e_u"],
                                  description="Arm model; must match the running robot. The collision matrices "
                                              "(*.srdf) were computed for rb3_1200e."),
            DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("tool", default_value="two_finger",
                                  choices=["none", "two_finger", "vacuum", "marker"],
                                  description="PLACEHOLDER tool; must match the tool of the running controllers."),
            DeclareLaunchArgument("kinematics", default_value="kdl", choices=["kdl", "pick_ik"],
                                  description="IK solver for group arm (Stage 5 benchmark)."),
            OpaqueFunction(function=launch_setup),
        ]
    )
