"""Pick-and-place EXECUTED in Gazebo (headless, simulated robot only): plan with MTC, execute through move_group,
check the cube ends up in the storage box, reset the cube, repeat. Set RB3_MTC_REPEATS to change the repeat count; every run must succeed."""
import os
import re
import subprocess
import tempfile
import time
import unittest

import launch
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

WORLD = "rb3_pick_place"
REPEATS = int(os.environ.get("RB3_MTC_REPEATS", "5"))
MIN_RATE = 1.0
SCALE = os.environ.get("RB3_MTC_SCALE", "0.3")
CUBES = {"red_cube": ("cube_red", (0.45, -0.20, 0.4255))}
OVERRIDE = f"mtc:\n  ros__parameters:\n    execute: true\n    keep_alive: false\n    velocity_scale: {SCALE}\n    acceleration_scale: {SCALE}\n"


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_moveit_config")
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim_moveit.launch.py")),
        launch_arguments={"rviz": "false", "headless": "true", "world": WORLD + ".sdf"}.items())
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


def cube_position(model):
    out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", f"/world/{WORLD}/pose/info"],
                         capture_output=True, text=True, timeout=30).stdout
    m = re.search(r'name: "' + model + r'"\s+id: \d+\s+position \{([^}]*)\}', out)
    assert m, f"{model} not found in the pose stream"
    v = dict(re.findall(r"([xyz]): (-?[\d.e+-]+)", m.group(1)))
    return [float(v.get(a, 0.0)) for a in "xyz"]


def reset_cube(model, pos):
    req = f'name: "{model}" position {{x: {pos[0]} y: {pos[1]} z: {pos[2]}}} orientation {{w: 1}}'
    subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/set_pose", "--reqtype", "gz.msgs.Pose",
                    "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req],
                   check=True, capture_output=True, timeout=30)


def reset_robot():
    """Open the gripper and send the arm home directly (no planning, so it works from any state)."""
    subprocess.run(["ros2", "action", "send_goal", "/gripper_controller/gripper_cmd",
                    "control_msgs/action/GripperCommand", "{command: {position: 0.0, max_effort: 10.0}}"],
                   capture_output=True, timeout=60)
    goal = ("{trajectory: {joint_names: [base, shoulder, elbow, wrist1, wrist2, wrist3], points: "
            "[{positions: [0, 0, 0, 0, 0, 0], velocities: [0, 0, 0, 0, 0, 0], time_from_start: {sec: 8}}]}}")
    subprocess.run(["ros2", "action", "send_goal", "/joint_trajectory_controller/follow_joint_trajectory",
                    "control_msgs/action/FollowJointTrajectory", goal], capture_output=True, timeout=60)


def in_box(p):
    return 0.60 < p[0] < 0.80 and -0.075 < p[1] < 0.075 and 0.425 < p[2] < 0.445


class TestMtcExecute(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("mtc_exec_wait")
        from controller_manager_msgs.srv import ListControllers
        cli = cls.node.create_client(ListControllers, "/controller_manager/list_controllers")
        assert cli.wait_for_service(timeout_sec=120.0)
        end = time.time() + 120
        while time.time() < end:
            fut = cli.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(cls.node, fut, timeout_sec=5.0)
            if fut.result() and {c.name for c in fut.result().controller if c.state == "active"} >= {
                    "gripper_controller", "joint_trajectory_controller", "joint_state_broadcaster"}:
                break
            time.sleep(1)
        end = time.time() + 8
        while time.time() < end:
            rclpy.spin_once(cls.node, timeout_sec=0.1)
        f = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
        f.write(OVERRIDE)
        f.close()
        cls.override = f.name

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def run_task(self, obj, timeout=420):
        t0 = time.time()
        out = subprocess.run(
            ["ros2", "launch", "rb3_mtc", "mtc.launch.py", "task:=pick_place", f"target_object:={obj}",
             "use_sim_time:=true", f"overrides:={self.override}"],
            capture_output=True, text=True, timeout=timeout)
        text = out.stdout + out.stderr
        m = re.search(r"RESULT task=\S+ object=\S* solutions=(\d+)", text)
        e = re.search(r"EXECUTION error_code=(-?\d+)", text)
        return (int(m.group(1)) if m else None), (int(e.group(1)) if e else None), time.time() - t0, text

    def test_pick_and_place_red_cube_repeated(self):
        model, home = CUBES["red_cube"]
        results = []
        for i in range(REPEATS):
            reset_robot()
            reset_cube(model, home)
            time.sleep(2.0)
            start = cube_position(model)
            n, ec, secs, text = self.run_task("red_cube")
            time.sleep(1.5)
            end = cube_position(model)
            ok = ec == 1 and in_box(end)
            print(f"run {i + 1}/{REPEATS}: solutions {n}, execution code {ec}, {secs:.0f} s, cube "
                  f"{[round(x, 3) for x in start]} -> {[round(x, 3) for x in end]}, in box: {in_box(end)}")
            results.append(ok)
            if not ok:
                print(text[-2500:])
        print(f"pick-and-place success: {sum(results)}/{REPEATS}")
        self.assertGreaterEqual(sum(results) / REPEATS, MIN_RATE, results)
