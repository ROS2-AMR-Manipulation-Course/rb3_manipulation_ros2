"""Perception-driven MTC (plan only, simulation only): a cube displaced from its nominal pose is measured from its ArUco
marker (simulated D435i), and MTC plans the pick at the measured pose. Needs rb3_aruco (camera + detector)."""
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
# red cube moved from its nominal (0.45, -0.20) by 3 cm in x and 5 cm in y; true yaw 0
TRUE = (0.42, -0.15)
# Start the MTC node only after this sim time: it is past the 20 s perception timeout, so a timer that starts before the
# first /clock message (node time 0) expires as soon as the clock arrives.
LATE_START = 25.0
OVERRIDE = "mtc:\n  ros__parameters:\n    execute: false\n    keep_alive: false\n"


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_aruco")
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "pick_with_vision.launch.py")),
        launch_arguments={"rviz": "false", "headless": "true"}.items())
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


class TestMtcPerception(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("mtc_perception_wait")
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

    def wait_sim_time(self, seconds):
        from rclpy.qos import qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        now = [0.0]
        sub = self.node.create_subscription(
            Clock, "/clock", lambda m: now.__setitem__(0, m.clock.sec + m.clock.nanosec * 1e-9), qos_profile_sensor_data)
        end = time.time() + 180
        while now[0] <= seconds and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.5)
        self.node.destroy_subscription(sub)
        self.assertGreater(now[0], seconds, "simulation clock did not advance")

    def test_displaced_cube_is_measured_and_planned(self):
        req = (f'name: "cube_red" position {{x: {TRUE[0]} y: {TRUE[1]} z: 0.4255}} orientation {{w: 1}}')
        subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/set_pose", "--reqtype", "gz.msgs.Pose",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req],
                       check=True, capture_output=True, timeout=30)
        time.sleep(3.0)
        self.wait_sim_time(LATE_START)
        out = subprocess.run(
            ["ros2", "launch", "rb3_mtc", "mtc.launch.py", "task:=pick", "target_object:=red_cube",
             "use_sim_time:=true", "perception:=true", f"overrides:={self.override}"],
            capture_output=True, text=True, timeout=300)
        text = out.stdout + out.stderr
        m = re.search(r"PERCEPTION object=red_cube marker=0 nominal=\[[^\]]*\] measured=\[([-\d.e+]+),([-\d.e+]+),([-\d.e+]+)\]"
                      r" yaw_deg=([-\d.e+]+)", text)
        self.assertIsNotNone(m, text[-2000:])
        x, y, z, yaw = (float(v) for v in m.groups())
        self.assertAlmostEqual(x, TRUE[0], delta=0.005)
        self.assertAlmostEqual(y, TRUE[1], delta=0.005)
        self.assertAlmostEqual(z, 0.425, delta=0.001)  # nominal z is kept
        self.assertLess(abs(yaw), 3.0)
        r = re.search(r"RESULT task=pick object=red_cube solutions=(\d+)", text)
        self.assertIsNotNone(r, text[-2000:])
        self.assertGreater(int(r.group(1)), 0)
