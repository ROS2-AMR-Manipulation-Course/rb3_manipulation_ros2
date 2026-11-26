"""V3: three boxes of all sizes on the moving warehouse belt: one tracking ID each, speed within 0.02 m/s while moving
steadily and near zero when stopped. The detector reads only the camera; this test uses Gazebo's true poses and the
belt service. Gazebo headless. SIMULATION ONLY."""
import math
import os
import sys
import threading
import time
import unittest

os.environ.setdefault("GZ_PARTITION", f"rb3_tracking_test_{os.getpid()}")

import launch
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rb3_vision_msgs.msg import TrackedBoxArray
from std_srvs.srv import SetBool
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # shared Gazebo helpers
from test_box_detector_sim import BELT_TOP, BOXES, SIZES, set_pose

BELT_SPEED = 0.15
SPEED_LIMIT = 0.02                   # m/s, the V3 target
SETTLE = 1.5                         # s allowed after the belt starts or stops before the speed must be right
# footprints 4 cm apart; the front box can travel 0.53 m (about 3.5 s of running) before it leaves the searched area
START = {"pkg_s1": -0.60, "pkg_m1": -0.36, "pkg_l1": -0.02}


@pytest.mark.launch_test
def generate_test_description():
    def include(package, name, **arguments):
        path = os.path.join(get_package_share_directory(package), "launch", name)
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())

    return launch.LaunchDescription([include("rb3_sim", "sim.launch.py", world="warehouse", headless="true"),
                                     include("rb3_vision", "box_detector.launch.py"),
                                     launch_testing.actions.ReadyToTest()])


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class TestBoxTracking(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("box_tracking_test")
        cls.messages = []
        cls.node.create_subscription(TrackedBoxArray, "/vision/tracked_boxes", cls.messages.append, 100)
        cls.client = cls.node.create_client(SetBool, "/conveyor/set_running")
        cls.lock = threading.Lock()
        cls.truth = []               # (sim time, {name: x})
        cls.gz = GzNode()
        cls.gz.subscribe(Pose_V, "/world/warehouse_sorting/pose/info", cls._on_poses)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_poses(cls, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        poses = {p.name: p.position.x for p in msg.pose if p.name in BOXES}
        with cls.lock:
            cls.truth.append((stamp, poses))
            del cls.truth[:-3000]

    def sim_now(self):
        with self.lock:
            return self.truth[-1][0] if self.truth else 0.0

    def true_x(self, stamp):
        with self.lock:
            return min(self.truth, key=lambda s: abs(s[0] - stamp))[1]

    def spin_sim(self, duration):
        start, end = self.sim_now(), time.time() + 60 + 5 * duration
        while self.sim_now() - start < duration:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            self.assertLess(time.time(), end, "simulation time did not advance")

    def belt(self, running):
        self.assertTrue(self.client.wait_for_service(timeout_sec=60.0))
        future = self.client.call_async(SetBool.Request(data=running))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=20.0)
        self.assertTrue(future.result() and future.result().success)
        return self.sim_now()

    def named(self, message, names):
        """{model: TrackedBox} for one message; every one of `names` must be there exactly once."""
        truth = self.true_x(seconds(message.header.stamp))
        found = {}
        for item in message.boxes:
            x = item.detection.bbox.center.position.x
            name = min(truth, key=lambda n: abs(truth[n] - x))
            self.assertLess(abs(truth[name] - x), 0.03, f"detection at x={x:.3f} matches no box: {truth}")
            self.assertNotIn(name, found, "two detections for one box")
            found[name] = item
        self.assertEqual(set(found), set(names), f"boxes at {seconds(message.header.stamp):.2f} s")
        return found, truth

    def check_phase(self, label, begin, end, speed, ids):
        """All frames from `begin` (belt command) on keep the IDs; from begin + SETTLE the speed must be right.
        speed None: only the IDs are checked."""
        frames = [m for m in self.messages if begin <= seconds(m.header.stamp) <= end]
        self.assertGreater(len(frames), 10, label)
        worst_speed = worst_position = 0.0
        last_wrong = begin
        steady = 0
        for message in frames:
            found, truth = self.named(message, ids)
            stamp = seconds(message.header.stamp)
            for name, item in found.items():
                self.assertEqual(item.track_id, ids[name], f"{label}: {name} changed its ID at {stamp:.2f} s")
                self.assertEqual(item.detection.id, str(item.track_id))
                self.assertEqual(item.detection.results[0].hypothesis.class_id, BOXES[name])
                if speed is None:
                    continue
                error = math.hypot(item.velocity.x - speed, item.velocity.y)
                if not item.velocity_valid or error > SPEED_LIMIT:
                    last_wrong = stamp
                if stamp >= begin + SETTLE:
                    self.assertTrue(item.velocity_valid, f"{label} {name}")
                    self.assertLessEqual(error, SPEED_LIMIT,
                                         f"{label} {name} at +{stamp - begin:.2f} s: velocity {item.velocity}")
                    worst_speed = max(worst_speed, error)
                    worst_position = max(worst_position,
                                         abs(item.detection.bbox.center.position.x - truth[name]))
                    steady += 1
        if speed is None:
            print(f"V3 {label}: {len(frames)} frames, IDs unchanged")
            return
        self.assertGreater(steady, 10, label)
        print(f"V3 {label}: {len(frames)} frames, IDs unchanged; speed right from +{last_wrong - begin:.2f} s; "
              f"steady worst speed error {worst_speed:.4f} m/s, x error {worst_position * 1000:.1f} mm")

    def place(self):
        """Parks every box, then puts the three on the belt; returns their new tracking IDs."""
        for i, name in enumerate(BOXES):
            set_pose(name, 3.0 + 0.8 * i, 3.0, 0.2)
        self.spin_sim(2.0)           # longer than the tracker keeps a lost box
        for name, x in START.items():
            set_pose(name, x, 0.70, BELT_TOP + SIZES[BOXES[name]][2] / 2 + 0.002)
        self.spin_sim(3.0)
        found, _ = self.named(self.messages[-1], START)
        ids = {name: item.track_id for name, item in found.items()}
        self.assertEqual(len(set(ids.values())), 3)
        return ids

    def test_track_moving_and_stopped_boxes(self):
        end = time.time() + 120
        while time.time() < end and not (self.messages and self.sim_now() > 0):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertTrue(self.messages, "no tracked boxes")
        self.belt(False)

        # speed: at rest, one continuous run, stopped
        ids = self.place()
        rest = self.sim_now()
        self.spin_sim(2.0)
        self.check_phase("at rest", rest - SETTLE, self.sim_now() - 0.3, 0.0, ids)
        started = self.belt(True)
        self.spin_sim(2.9)
        self.check_phase("moving", started, self.sim_now() - 0.2, BELT_SPEED, ids)
        stopped = self.belt(False)
        self.spin_sim(3.0)
        self.check_phase("after the stop", stopped, self.sim_now() - 0.3, 0.0, ids)

        # IDs across stop and restart
        ids = self.place()
        begin = self.sim_now()
        self.belt(True)
        self.spin_sim(1.2)
        self.belt(False)
        self.spin_sim(1.5)
        self.belt(True)
        self.spin_sim(1.4)
        stopped = self.belt(False)
        self.spin_sim(3.0)
        self.check_phase("run, stop, run, stop", begin, self.sim_now() - 0.3, None, ids)
        self.check_phase("after the second stop", stopped, self.sim_now() - 0.3, 0.0, ids)

        # a box that really leaves and comes back is a new box
        old = ids.pop("pkg_s1")
        set_pose("pkg_s1", 3.0, 3.0, 0.2)
        self.spin_sim(2.5)
        self.named(self.messages[-1], ids)
        set_pose("pkg_s1", -0.55, 0.70, BELT_TOP + 0.077)
        self.spin_sim(2.0)
        found, _ = self.named(self.messages[-1], [*ids, "pkg_s1"])
        self.assertGreater(found["pkg_s1"].track_id, max([old, *ids.values()]))
        self.assertEqual({n: found[n].track_id for n in ids}, ids)
        print(f"V3 box taken away and put back: ID {old} -> {found['pkg_s1'].track_id}, others unchanged")

        # boxes riding out of the searched area (where detections can flicker) get no second ID on the way
        ids = self.place()
        begin = len(self.messages)
        self.belt(True)
        self.spin_sim(8.5)           # every box passes the end of the searched area
        self.belt(False)
        seen = {}
        for message in self.messages[begin:]:
            truth = self.true_x(seconds(message.header.stamp))
            for item in message.boxes:
                x = item.detection.bbox.center.position.x
                name = min(START, key=lambda n: abs(truth[n] - x))
                if abs(truth[name] - x) < 0.03:
                    seen.setdefault(name, set()).add(item.track_id)
        self.assertEqual(seen, {name: {track_id} for name, track_id in ids.items()})
        self.assertEqual(len(self.messages[-1].boxes), 0, "boxes still reported after leaving the searched area")
        print(f"V3 leaving the searched area: one ID per box {ids}, none left at the end")
