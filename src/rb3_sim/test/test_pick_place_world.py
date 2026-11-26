"""Headless test of the pick-and-place world: controllers active, cubes present and at rest. Simulation only."""
import os
import re
import subprocess
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

CUBES = ["cube_red", "cube_blue", "cube_yellow"]
TOPIC = "/world/rb3_pick_place/dynamic_pose/info"


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_sim")
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim.launch.py")),
        launch_arguments={
            "headless": "true",
            "world": "rb3_pick_place.sdf",
        }.items(),
    )
    return launch.LaunchDescription([sim, launch_testing.actions.ReadyToTest()])


def cube_positions():
    out = subprocess.run(["gz", "topic", "-e", "-t", TOPIC, "-n", "1"],
                         capture_output=True, text=True, timeout=15).stdout
    res = {}
    for blk in re.split(r"\npose \{", out):
        name = re.search(r'name: "(cube_\w+)"', blk)
        pos = re.search(r"position \{(.*?)\}", blk, re.S)
        if name and pos:
            res[name.group(1)] = [float(v) for v in re.findall(r"[xyz]: (-?[\d.e+-]+)", pos.group(1))]
    return res


class TestWorld(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("rb3_world_test")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_cubes_at_rest(self):
        client = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        self.assertTrue(client.wait_for_service(timeout_sec=90.0), "controller_manager not up")
        end = time.time() + 90
        ok = False
        while time.time() < end and not ok:
            fut = client.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(self.node, fut, timeout_sec=5.0)
            if fut.done():
                st = {c.name: c.state for c in fut.result().controller}
                ok = (st.get("joint_state_broadcaster") == "active"
                      and st.get("joint_trajectory_controller") == "active")
            time.sleep(1.0)
        self.assertTrue(ok, "controllers not active")

        time.sleep(3.0)
        first = cube_positions()
        self.assertEqual(sorted(first), sorted(CUBES))
        for c in CUBES:  # resting on the table top (z = 0.40 + 0.025)
            self.assertAlmostEqual(first[c][2], 0.425, delta=0.002)
        time.sleep(20.0)
        last = cube_positions()
        moved = max(abs(last[c][i] - first[c][i]) for c in CUBES for i in range(3))
        print(f"max cube movement over 20 s: {moved:.2e} m")
        self.assertLess(moved, 1e-3)
