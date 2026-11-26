"""Mini production line world (rb3_conveyor.sdf): the roller conveyor carries cartons, the belt can be stopped.

Simulation only (Gazebo headless, no real robot). Uses gz-transport directly.
"""
import os
import threading
import time
import unittest

# own Gazebo transport partition so another simulation on this machine cannot interfere
os.environ.setdefault("GZ_PARTITION", f"rb3_conveyor_test_{os.getpid()}")

import launch  # noqa: E402
import launch_ros.actions  # noqa: E402,F401
import launch_testing.actions  # noqa: E402
import pytest  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from gz.msgs10.double_pb2 import Double  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node as GzNode  # noqa: E402
from launch.actions import IncludeLaunchDescription  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402

BELT_Y, BELT_TOP, BELT_SPEED, ROLLER_R = 0.50, 0.40, 0.15, 0.02


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_sim")
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "conveyor.launch.py")),
        launch_arguments={"headless": "true", "interval": "4.0"}.items())
    return launch.LaunchDescription([sim, launch_testing.actions.ReadyToTest()])


class TestConveyor(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.lock = threading.Lock()
        cls.latest = {}      # name -> (x, y, z)
        cls.stamp = 0.0      # sim time of the latest message
        cls.gz = GzNode()
        cls.gz.subscribe(Pose_V, "/world/rb3_conveyor/pose/info", cls._on_poses)
        cls.cmd = cls.gz.advertise("/conveyor/cmd_vel", Double)

    @classmethod
    def _on_poses(cls, msg):
        with cls.lock:
            cls.stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            cls.latest = {p.name: (p.position.x, p.position.y, p.position.z) for p in msg.pose}

    def snapshot(self):
        with self.lock:
            return self.stamp, dict(self.latest)

    def wait_for(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if cond(self.snapshot()[1]):
                return True
            time.sleep(0.2)
        return False

    @staticmethod
    def cartons(poses):
        return {k: v for k, v in poses.items() if k.startswith("pkg_")}

    def track(self, name, seconds):
        """(sim_time, position) samples of one carton."""
        out = []
        t0 = self.snapshot()[0]
        while self.snapshot()[0] - t0 < seconds:
            t, poses = self.snapshot()
            if name in poses:
                out.append((t, poses[name]))
            time.sleep(0.25)
        return out

    def test_c01_world_objects_and_carton_spawn(self):
        self.assertTrue(self.wait_for(lambda p: "conveyor" in p and "rb3" in p, 120.0), "no conveyor / robot")
        for name in ("collection_crate", "place_bin", "place_stand"):
            self.assertIn(name, self.snapshot()[1])
        self.assertTrue(self.wait_for(lambda p: bool(self.cartons(p)), 60.0), "no carton spawned")

    def test_c02_carton_rides_the_belt(self):
        self.assertTrue(self.wait_for(lambda p: bool(self.cartons(p)), 60.0))
        name = sorted(self.cartons(self.snapshot()[1]))[0]
        s = self.track(name, 6.0)
        self.assertGreater(len(s), 10)
        (t0, p0), (t1, p1) = s[0], s[-1]
        speed = (p1[0] - p0[0]) / (t1 - t0)
        print(f"{name}: speed {speed:.3f} m/s (belt surface {BELT_SPEED}), y {p1[1]:.3f}, z {p1[2]:.3f}")
        self.assertGreater(speed, 0.5 * BELT_SPEED)
        self.assertLess(speed, 1.3 * BELT_SPEED)
        for _, p in s:
            self.assertLess(abs(p[1] - BELT_Y), 0.06, "carton drifted sideways")
            self.assertGreater(p[2], BELT_TOP, "carton below the belt surface")
            self.assertLess(p[2], BELT_TOP + 0.10, "carton not resting on the belt")

    def test_c03_belt_stop_and_restart(self):
        self.assertTrue(self.wait_for(lambda p: bool(self.cartons(p)), 60.0))

        def on_belt(p):
            return {k: v for k, v in self.cartons(p).items() if -0.5 < v[0] < 0.4}
        self.assertTrue(self.wait_for(lambda p: bool(on_belt(p)), 60.0), "no carton on the belt")
        name = sorted(on_belt(self.snapshot()[1]))[0]
        msg = Double()
        msg.data = 0.0
        self.cmd.publish(msg)
        time.sleep(2.0)   # let it come to rest
        s = self.track(name, 4.0)
        drift = abs(s[-1][1][0] - s[0][1][0])
        print(f"belt stopped: {name} moved {drift * 1000:.1f} mm in 4 s")
        self.assertLess(drift, 0.02)
        msg.data = BELT_SPEED / ROLLER_R
        self.cmd.publish(msg)
        s = self.track(name, 5.0)
        moved = s[-1][1][0] - s[0][1][0]
        print(f"belt restarted: {name} moved {moved:.3f} m in 5 s")
        self.assertGreater(moved, 0.3)

    def test_c04_cartons_leave_and_are_removed(self):
        self.assertTrue(self.wait_for(lambda p: any(v[0] > 0.8 for v in self.cartons(p).values()), 90.0),
                        "no carton reached the belt end")
        self.assertTrue(self.wait_for(lambda p: all(v[0] < 0.96 for v in self.cartons(p).values()), 30.0),
                        "cartons past the belt end were not removed")
