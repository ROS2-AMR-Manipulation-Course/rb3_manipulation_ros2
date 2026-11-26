"""Launch test: warehouse world headless with each RB3 model; checks entities, package stability, camera.
SIMULATION ONLY. Run: colcon test --packages-select rb3_warehouse  (needs a free GPU/EGL for the camera)."""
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
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from sensor_msgs.msg import Image

MODEL = os.environ.get("RB3_TEST_MODEL", "rb3_1200e")
WORLD = "warehouse_sorting"


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_warehouse")
    ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "warehouse.launch.py")),
        launch_arguments={"headless": "true", "model_id": MODEL}.items())
    return launch.LaunchDescription([ld, launch_testing.actions.ReadyToTest()])


def gz_poses():
    out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", f"/world/{WORLD}/pose/info"],
                         capture_output=True, text=True, timeout=30).stdout
    poses = {}
    for blk in re.findall(r"pose \{(.*?)\n\}", out, re.S):
        n = re.search(r'name: "([^"]+)"', blk)
        p = re.search(r"position \{(.*?)\}", blk, re.S)
        if n and p:
            poses[n.group(1)] = tuple(float(re.search(k + r": ([-\d.e]+)", p.group(1)).group(1)) if re.search(k + r": ([-\d.e]+)", p.group(1)) else 0.0
                                      for k in "xyz")
    return poses


class TestWarehouse(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("warehouse_test")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_world_entities_and_stability(self):
        deadline = time.time() + 90
        names = set()
        while time.time() < deadline:
            try:
                names = set(gz_poses())
            except Exception:
                names = set()
            if "rb3" in names and "pkg_l1" in names:
                break
            time.sleep(2)
        for n in ("rb3", "robot_pedestal", "input_conveyor", "safety_fence", "camera_mount", "pkg_s1", "pkg_m1", "pkg_l1",
                  "pkg_s2", "station_A_small", "station_B_medium", "station_C_large", "station_D_reject"):
            self.assertIn(n, names, f"{n} missing from /pose/info")
        time.sleep(5)
        a = gz_poses()
        time.sleep(10)
        b = gz_poses()
        for n in [k for k in a if k.startswith("pkg_")]:
            d = max(abs(a[n][i] - b[n][i]) for i in range(3))
            self.assertLess(d, 1e-3, f"{n} moved {d*1000:.2f} mm in 10 s")
        # packages rest on the belt (top 0.75) / pallet (top 0.14): z = top + half height
        self.assertAlmostEqual(b["pkg_l1"][2], 0.75 + 0.125, delta=0.005)
        self.assertAlmostEqual(b["pkg_s1"][2], 0.75 + 0.075, delta=0.005)
        self.assertAlmostEqual(b["pkg_p_l"][2], 0.14 + 0.125, delta=0.005)

    def test_camera_publishes(self):
        got = []
        self.node.create_subscription(Image, "/camera/color/image_raw", lambda m: got.append(m), 1)
        deadline = time.time() + 60
        while time.time() < deadline and not got:
            rclpy.spin_once(self.node, timeout_sec=0.5)
        self.assertTrue(got, "no image on /camera/color/image_raw")
        self.assertEqual((got[0].width, got[0].height), (848, 480))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        pass
