"""End to end, simulation only: the three cubes are moved and rotated, the simulated D435i + ArUco detector measure them,
and MTC picks them (two-finger placeholder gripper) and places them into the box slots (pick_place_all, perception on)."""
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

import math

WORLD = "rb3_pick_place"
# model: (x, y, yaw_deg), each 3-12 cm from the nominal spot
LAYOUT = {"cube_red": (0.42, -0.15, 10.0), "cube_blue": (0.48, 0.03, 20.0), "cube_yellow": (0.40, 0.22, -15.0)}
OVERRIDE = "mtc:\n  ros__parameters:\n    execute: true\n    keep_alive: false\n"


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_aruco")
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "pick_with_vision.launch.py")),
        launch_arguments={"rviz": "false", "headless": "true"}.items())
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


def positions():
    out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", f"/world/{WORLD}/pose/info"],
                         capture_output=True, text=True, timeout=30).stdout
    res = {}
    for name in LAYOUT:
        m = re.search(r'name: "' + name + r'"\s+id: \d+\s+position \{([^}]*)\}', out)
        v = dict(re.findall(r"([xyz]): (-?[\d.e+-]+)", m.group(1)))
        res[name] = [float(v.get(a, 0.0)) for a in "xyz"]
    return res


def in_box(p):
    return 0.58 < p[0] < 0.82 and -0.075 < p[1] < 0.075 and 0.425 < p[2] < 0.445


class TestVisionPick(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("vision_pick_wait")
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
        f = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
        f.write(OVERRIDE)
        f.close()
        cls.override = f.name

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_displaced_cubes_are_picked_and_placed(self):
        time.sleep(8.0)
        for name, (x, y, yaw) in LAYOUT.items():
            a = math.radians(yaw)
            req = (f'name: "{name}" position {{x: {x} y: {y} z: 0.4255}} '
                   f'orientation {{z: {math.sin(a / 2):.5f} w: {math.cos(a / 2):.5f}}}')
            subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/set_pose", "--reqtype", "gz.msgs.Pose",
                            "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req],
                           check=True, capture_output=True, timeout=30)
        time.sleep(4.0)
        out = subprocess.run(
            ["ros2", "launch", "rb3_mtc", "mtc.launch.py", "task:=pick_place_all", "use_sim_time:=true",
             "perception:=true", f"overrides:={self.override}"],
            capture_output=True, text=True, timeout=800)
        text = out.stdout + out.stderr
        self.assertIn("SEQUENCE placed=3/3", text, text[-2500:])
        time.sleep(1.5)
        end = positions()
        print({k: [round(v, 3) for v in p] for k, p in end.items()})
        for name, p in end.items():
            self.assertTrue(in_box(p), f"{name} not in the box: {p}")
