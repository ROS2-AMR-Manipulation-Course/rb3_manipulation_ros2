"""The one place that assembles the RB3 MoveIt parameters. Used by move_group.launch.py and the rb3_mtc launches, so
move_group and its clients always get the same robot, collision matrix and planners. Simulation / fake hardware only."""
from moveit_configs_utils import MoveItConfigsBuilder

TOOLS = ["none", "two_finger", "vacuum", "marker"]  # PLACEHOLDER tools of rb3_gripper


def rb3_moveit_configs(tool="two_finger", model_id="rb3_1200e", kinematics="kdl", publish_semantic=False):
    """Returns the MoveItConfigs object (`.to_dict()` gives the node parameters).

    publish_semantic: True for move_group, which publishes /robot_description_semantic for other nodes.
    """
    # per-tool semantic description (collision matrix, groups) and controller list; the two-finger files keep
    # their original names. The collision matrices were computed for rb3_1200e.
    suffix = "" if tool == "two_finger" else f"_{tool}"
    controllers = "moveit_controllers.yaml" if tool == "two_finger" else "moveit_controllers_arm_only.yaml"
    kinematics_file = "kinematics_pick_ik.yaml" if kinematics == "pick_ik" else "kinematics.yaml"
    builder = (
        MoveItConfigsBuilder("rb3", package_name="rb3_moveit_config")
        .robot_description(file_path="config/rb3.urdf.xacro",
                           mappings={"model_id": model_id, "tool": tool, "use_fake_hardware": "true"})
        .robot_description_semantic(file_path=f"config/rb3{suffix}.srdf")
        .robot_description_kinematics(file_path=f"config/{kinematics_file}")
        .joint_limits(file_path="config/joint_limits.yaml")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .trajectory_execution(file_path=f"config/{controllers}")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"])
    )
    if publish_semantic:
        # robot_state_publisher (fake.launch.py / sim.launch.py) is the only publisher of /robot_description:
        # a second publisher would let Gazebo spawn the wrong description.
        builder = builder.planning_scene_monitor(publish_robot_description=False,
                                                 publish_robot_description_semantic=True)
    return builder.to_moveit_configs()
