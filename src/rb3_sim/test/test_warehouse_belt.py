"""V2: the warehouse roller belt. It starts stopped; every package size rides it steadily, stays on it, and can be
stopped and restarted through /conveyor/set_running. Gazebo headless. SIMULATION ONLY."""
import math
import os
import subprocess
import threading
import time
import unittest

os.environ.setdefault("GZ_PARTITION", f"rb3_belt_test_{os.getpid()}")

import launch
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from std_srvs.srv import SetBool

WORLD = "warehouse_sorting"
BELT_TOP, BELT_Y, SPEED = 0.75, 0.70, 0.15
HALF_HEIGHT = {"pkg_s1": 0.075, "pkg_m1": 0.10, "pkg_l1": 0.125}


@pytest.mark.launch_test
def generate_test_description():
    path = os.path.join(get_package_share_directory("rb3_sim"), "launch", "warehouse.launch.py")
    return launch.LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments={"headless": "true"}.items()),
        launch_testing.actions.ReadyToTest()])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class TestWarehouseBelt(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("belt_test")
        cls.client = cls.node.create_client(SetBool, "/conveyor/set_running")
        cls.lock = threading.Lock()
        cls.latest = (0.0, {})
        cls.gz = GzNode()
        cls.gz.subscribe(Pose_V, f"/world/{WORLD}/pose/info", cls._on_poses)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_poses(cls, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        poses = {p.name: (p.position.x, p.position.y, p.position.z, yaw_of(p.orientation))
                 for p in msg.pose if p.name.startswith("pkg_")}
        with cls.lock:
            cls.latest = (stamp, poses)

    def sample(self):
        with self.lock:
            return self.latest

    def wait_sim(self, seconds):
        """Waits `seconds` of simulation time; returns every pose sample seen meanwhile."""
        start, _ = self.sample()
        seen, last, end = [], start, time.time() + 60 + 5 * seconds
        while time.time() < end:
            stamp, poses = self.sample()
            if stamp > last:
                seen.append((stamp, poses))
                last = stamp
            if stamp - start >= seconds:
                return seen
            time.sleep(0.01)
        self.fail("simulation time did not advance")

    def belt(self, running):
        self.assertTrue(self.client.wait_for_service(timeout_sec=60.0), "no /conveyor/set_running")
        future = self.client.call_async(SetBool.Request(data=running))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=20.0)
        self.assertTrue(future.result() and future.result().success)

    def set_pose(self, name, x, y, z, yaw=0.0):
        request = (f'name: "{name}" position {{x: {x} y: {y} z: {z}}} '
                   f'orientation {{z: {math.sin(yaw / 2):.6f} w: {math.cos(yaw / 2):.6f}}}')
        subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/set_pose", "--reqtype", "gz.msgs.Pose", "--reptype",
                        "gz.msgs.Boolean", "--timeout", "3000", "--req", request],
                       check=True, capture_output=True, timeout=30)

    def test_b01_belt_starts_stopped(self):
        end = time.time() + 120
        while time.time() < end and not set(HALF_HEIGHT) <= set(self.sample()[1]):
            time.sleep(0.5)
        self.assertTrue(set(HALF_HEIGHT) <= set(self.sample()[1]), "packages not in the world")
        self.wait_sim(3.0)
        before = self.sample()[1]
        self.wait_sim(5.0)
        after = self.sample()[1]
        for name in ("pkg_s1", "pkg_m1", "pkg_l1", "pkg_s2"):
            moved = math.dist(before[name][:3], after[name][:3])
            self.assertLess(moved, 0.002, f"{name} moved {moved * 1000:.1f} mm with the belt stopped")

    def test_b02_each_size_rides_stops_and_restarts(self):
        for i, name in enumerate(("pkg_s2", "pkg_s1", "pkg_m1", "pkg_l1")):  # all four off the belt first
            self.set_pose(name, 3.0 + 0.8 * i, 3.0, 0.2)
        for name, half in HALF_HEIGHT.items():
            for start_yaw in (0.0, math.radians(20.0)):
                label = f"{name} yaw {math.degrees(start_yaw):.0f}"
                self.belt(False)
                self.set_pose(name, -0.48, BELT_Y, BELT_TOP + half + 0.002, start_yaw)
                self.wait_sim(2.0)
                self.belt(True)
                self.wait_sim(1.0)  # up to speed
                t0, p0 = self.sample()
                ride = self.wait_sim(4.0)
                t1, p1 = self.sample()
                speed = (p1[name][0] - p0[name][0]) / (t1 - t0)
                side = max(abs(p[name][1] - BELT_Y) for _, p in ride)
                height = max(abs(p[name][2] - (BELT_TOP + half)) for _, p in ride)
                turn = max(abs(math.degrees(p[name][3] - start_yaw)) for _, p in ride)
                print(f"V2 {label}: speed {speed:.3f} m/s, sideways {side * 1000:.1f} mm, "
                      f"height error {height * 1000:.1f} mm, turn {turn:.1f} deg")
                self.assertAlmostEqual(speed, SPEED, delta=0.015, msg=label)
                self.assertLess(side, 0.03, label)
                self.assertLess(height, 0.008, label)
                self.assertLess(turn, 10.0, label)

                self.belt(False)
                self.wait_sim(1.0)
                stopped = self.sample()[1][name]
                self.wait_sim(4.0)
                creep = math.dist(stopped[:3], self.sample()[1][name][:3])
                self.assertLess(creep, 0.005, f"{label}: moved {creep * 1000:.1f} mm after stopping")

                self.belt(True)
                self.wait_sim(1.5)
                gone = self.sample()[1][name][0] - stopped[0]
                self.assertGreater(gone, 0.15, f"{label}: moved only {gone:.3f} m after the restart")
                self.belt(False)
                print(f"V2 {label}: creep after stop {creep * 1000:.1f} mm, {gone:.2f} m in 1.5 s after restart")
                self.set_pose(name, 3.0 + 0.8 * list(HALF_HEIGHT).index(name), 3.0, 0.2)  # park it again
                self.wait_sim(0.5)
