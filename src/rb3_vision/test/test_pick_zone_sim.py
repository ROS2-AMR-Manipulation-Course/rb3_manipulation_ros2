"""V4: the belt brings a box into the pick zone and stops: 10 runs in a row, the whole box inside the zone and the
published measurement within the V1 limits of Gazebo's truth. Then two boxes in a row, and loss of the camera while the
belt runs. Gazebo headless. SIMULATION ONLY."""
import math
import os
import subprocess
import sys
import threading
import time
import unittest

os.environ.setdefault("GZ_PARTITION", f"rb3_pickzone_test_{os.getpid()}")

import launch
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rb3_vision_msgs.msg import TrackedBox
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # shared Gazebo helpers
from test_box_detector_sim import BELT_TOP, BOXES, SIZES, set_pose  # noqa: E402

ZONE = (-0.25, 0.25)
BASE_Z = 0.2
POSITION_LIMIT, SIZE_LIMIT, YAW_LIMIT = 0.01, 0.02, 5.0       # the V1 limits: m, m, deg
# (box, y, yaw deg, start x)
RUNS = [("pkg_s1", 0.70, 0, -0.55), ("pkg_m1", 0.70, 0, -0.52), ("pkg_l1", 0.70, 0, -0.45),
        ("pkg_s2", 0.64, 30, -0.50), ("pkg_m1", 0.74, 90, -0.55), ("pkg_l1", 0.70, 90, -0.50),
        ("pkg_s1", 0.76, 45, -0.40), ("pkg_m1", 0.66, 20, -0.47), ("pkg_l1", 0.70, 15, -0.46),
        ("pkg_s2", 0.70, -25, -0.33)]


@pytest.mark.launch_test
def generate_test_description():
    def include(package, name, **arguments):
        path = os.path.join(get_package_share_directory(package), "launch", name)
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())

    return launch.LaunchDescription([include("rb3_sim", "sim.launch.py", world="warehouse", headless="true"),
                                     include("rb3_vision", "pick_zone.launch.py"),
                                     launch_testing.actions.ReadyToTest()])


def yaw_of(q):
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def half_x(size, yaw):
    a = math.radians(yaw)
    return abs(size[0] / 2 * math.cos(a)) + abs(size[1] / 2 * math.sin(a))


class TestPickZone(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("pick_zone_test")
        latched = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.states, cls.held, cls.belt_states = [], [], []
        cls.node.create_subscription(String, "/pick_zone/state", lambda m: cls.states.append(m.data), latched)
        cls.node.create_subscription(TrackedBox, "/pick_zone/box", cls.held.append, latched)
        cls.node.create_subscription(Bool, "/conveyor/running", lambda m: cls.belt_states.append(m.data), 100)
        cls.enable = cls.node.create_client(SetBool, "/pick_zone/set_enabled")
        cls.resume = cls.node.create_client(Trigger, "/pick_zone/continue")
        cls.lock = threading.Lock()
        cls.poses, cls.sim_time = {}, 0.0
        cls.gz = GzNode()
        cls.gz.subscribe(Pose_V, "/world/warehouse_sorting/pose/info", cls._on_poses)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_poses(cls, msg):
        found = {p.name: (p.position.x, p.position.y, p.position.z, yaw_of(p.orientation))
                 for p in msg.pose if p.name in BOXES}
        with cls.lock:
            cls.sim_time = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            cls.poses.update(found)

    def truth(self, name):
        with self.lock:
            return self.poses[name]

    def sim_now(self):
        with self.lock:
            return self.sim_time

    def spin_sim(self, duration):
        start, end = self.sim_now(), time.time() + 60 + 5 * duration
        while self.sim_now() - start < duration:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            self.assertLess(time.time(), end, "simulation time did not advance")

    def spin_until(self, condition, seconds, what):
        end = time.time() + seconds
        while not condition():
            self.assertLess(time.time(), end, f"{what}; states: {self.states[-4:]}")
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(timeout_sec=60.0))
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=20.0)
        self.assertIsNotNone(future.result())
        return future.result()

    def park_all(self):
        for i, name in enumerate(BOXES):
            set_pose(name, 3.0 + 0.8 * i, 3.0, 0.2)
        self.spin_sim(1.5)

    def put(self, name, x, y, yaw):
        set_pose(name, x, y, BELT_TOP + SIZES[BOXES[name]][2] / 2 + 0.002, yaw)

    def wait_held(self, count):
        def done():
            self.assertFalse(self.states and self.states[-1].startswith("fault"), self.states[-1:])
            return len(self.held) > count and self.states[-1] == "holding"
        self.spin_until(done, 120, "no box was held")
        return self.held[-1]

    def check_held(self, item, name):
        """Published measurement against Gazebo, and the true footprint inside the zone, now and 1 s later."""
        x, y, z, yaw = self.truth(name)
        size = SIZES[BOXES[name]]
        d = item.detection.bbox
        # link0 (the published frame) is 0.2 m above the world origin
        position = math.dist((d.center.position.x, d.center.position.y, d.center.position.z), (x, y, z - BASE_Z))
        size_error = max(abs(a - b) for a, b in zip((d.size.x, d.size.y, d.size.z), size))
        measured_yaw = math.degrees(2 * math.atan2(d.center.orientation.z, d.center.orientation.w))
        period = 90.0 if size[0] == size[1] else 180.0
        yaw_error = abs((measured_yaw - yaw + period / 2) % period - period / 2)
        inside = min((x - half_x(size, yaw)) - ZONE[0], ZONE[1] - (x + half_x(size, yaw)))
        self.assertEqual(item.detection.results[0].hypothesis.class_id, BOXES[name])
        self.assertTrue(item.in_pick_zone)
        self.assertGreaterEqual(inside, 0.0, f"{name} not completely inside: x {x:.3f} yaw {yaw:.1f}")
        self.assertLessEqual(position, POSITION_LIMIT, f"{name}: position")
        self.assertLessEqual(size_error, SIZE_LIMIT, f"{name}: size")
        self.assertLessEqual(yaw_error, YAW_LIMIT, f"{name}: yaw {measured_yaw:.1f} true {yaw:.1f}")
        self.spin_sim(1.0)
        moved = math.dist(self.truth(name)[:3], (x, y, z))
        self.assertLessEqual(moved, 0.002, f"{name} still moving while held")
        self.assertIs(self.belt_states[-1], False)
        return x, inside, position, size_error, yaw_error, moved

    def test_01_ten_stops_in_a_row(self):
        self.spin_until(lambda: self.sim_now() > 0 and self.states, 120, "not started")
        self.assertEqual(self.states[-1], "idle")
        self.spin_sim(2.0)
        self.assertNotIn(True, self.belt_states, "the belt started although nothing enabled it")
        rows = []
        for run, (name, y, yaw, start) in enumerate(RUNS, 1):
            self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
            self.park_all()
            self.put(name, start, y, yaw)
            self.spin_sim(1.5)
            count = len(self.held)
            self.assertTrue(self.call(self.enable, SetBool.Request(data=True)).success)
            item = self.wait_held(count)
            x, inside, position, size_error, yaw_error, moved = self.check_held(item, name)
            rows.append((inside, abs(x), position, size_error, yaw_error))
            print(f"V4 run {run:2d} {name} yaw {yaw:4d} y {y:.2f}: stopped at x {x:+.3f}, {inside * 1000:.0f} mm "
                  f"inside; error position {position * 1000:.1f} mm, size {size_error * 1000:.1f} mm, "
                  f"yaw {yaw_error:.1f} deg; moved {moved * 1000:.1f} mm while held")
        print(f"V4 10/10: least margin {min(r[0] for r in rows) * 1000:.0f} mm, farthest from target "
              f"{max(r[1] for r in rows) * 1000:.0f} mm; worst position {max(r[2] for r in rows) * 1000:.1f} mm, "
              f"size {max(r[3] for r in rows) * 1000:.1f} mm, yaw {max(r[4] for r in rows):.1f} deg")

    def test_02_two_boxes_one_after_the_other(self):
        self.call(self.enable, SetBool.Request(data=False))
        self.park_all()
        self.put("pkg_s1", -0.30, 0.70, 0)
        self.put("pkg_m1", -0.57, 0.70, 0)
        self.spin_sim(1.5)
        self.assertFalse(self.call(self.resume, Trigger.Request()).success)    # nothing held yet
        count = len(self.held)
        self.call(self.enable, SetBool.Request(data=True))
        first = self.wait_held(count)
        self.check_held(first, "pkg_s1")
        self.assertTrue(self.call(self.resume, Trigger.Request()).success)
        self.spin_until(lambda: self.states[-1] != "holding", 20, "did not continue")
        second = self.wait_held(count + 1)
        self.check_held(second, "pkg_m1")
        self.assertNotEqual(first.track_id, second.track_id)
        print(f"V4 queue: held ID {first.track_id} (small), continued, held ID {second.track_id} (medium)")

    def test_03_camera_lost_while_running_stops_the_belt(self):
        self.call(self.enable, SetBool.Request(data=False))
        self.park_all()
        self.call(self.enable, SetBool.Request(data=True))
        self.spin_until(lambda: self.belt_states[-1] is True, 20, "belt did not start")

        def pause(value):          # pausing the simulation stops the camera images
            subprocess.run(["gz", "service", "-s", "/world/warehouse_sorting/control", "--reqtype",
                            "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
                            "--req", f"pause: {str(value).lower()}"], check=True, capture_output=True, timeout=20)

        pause(True)
        try:
            self.spin_until(lambda: self.states[-1].startswith("fault"), 20, "no watchdog fault")
            self.assertIn("no camera tracking", self.states[-1])
            self.spin_until(lambda: self.belt_states[-1] is False, 10, "belt not commanded off")
        finally:
            pause(False)
        self.spin_sim(2.0)
        self.assertTrue(self.states[-1].startswith("fault"), "a fault must stay")
        self.assertIs(self.belt_states[-1], False)
        self.assertFalse(self.call(self.enable, SetBool.Request(data=True)).success)
        self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
        self.spin_until(lambda: self.states[-1] == "idle", 10, "disable did not clear the fault")
        print("V4 camera lost: fault, belt off, stays off until disabled")

    # ---- unrecognised objects: {case: (boxes as (model, x offset from the large one, Gazebo z), yaw, x offset of the
    # middle of the whole object from the large box)}
    UNKNOWN = {"small stacked on large": ([("pkg_l1", 0.0, BELT_TOP + 0.127), ("pkg_s2", 0.02, BELT_TOP + 0.327)], 0, 0.0),
               "small touching large": ([("pkg_l1", 0.0, BELT_TOP + 0.127), ("pkg_s2", 0.2505, BELT_TOP + 0.077)], 0, 0.075),
               "stacked, turned 30 deg": ([("pkg_l1", 0.0, BELT_TOP + 0.127), ("pkg_s2", 0.0, BELT_TOP + 0.327)], 30, 0.0)}

    def build_object(self, case, x):
        layout, yaw, _ = self.UNKNOWN[case]
        for model, dx, z in layout:
            set_pose(model, x + dx, 0.70, z, yaw)
            self.spin_sim(0.4)
        self.spin_sim(1.2)

    def wait_unknown_fault(self, case, held_before):
        """The belt must stop with the whole object still on it and its middle before the stop position of a box."""
        self.spin_until(lambda: self.states[-1].startswith("fault"), 90, f"{case}: the belt did not stop")
        self.assertIn("unrecognised object", self.states[-1])
        self.spin_sim(1.0)
        layout, _, offset = self.UNKNOWN[case]
        where = {model: self.truth(model)[:3] for model, _, _ in layout}
        middle = where["pkg_l1"][0] + offset
        self.spin_sim(2.0)
        for model, _, z in layout:
            self.assertLess(math.dist(self.truth(model)[:3], where[model]), 0.003, f"{case}: {model} still moves")
            self.assertLess(abs(self.truth(model)[2] - z), 0.012, f"{case}: {model} fell or tipped")
        self.assertGreater(middle, -0.22, f"{case}: stopped too early")
        self.assertLess(middle, -0.05, f"{case}: stopped too late (near x 0 the boxes can be seen apart)")
        self.assertIs(self.belt_states[-1], False)
        self.assertEqual(len(self.held), held_before, "an unrecognised object must not be reported as a held box")
        self.assertFalse(self.call(self.resume, Trigger.Request()).success)
        self.assertFalse(self.call(self.enable, SetBool.Request(data=True)).success)
        return middle

    def test_04_unrecognised_objects_stop_the_belt(self):
        for case in self.UNKNOWN:
            for attempt in (1, 2):
                with self.subTest(case=case, attempt=attempt):
                    self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
                    self.park_all()
                    self.build_object(case, -0.48)
                    count = len(self.held)
                    self.assertTrue(self.call(self.enable, SetBool.Request(data=True)).success)
                    middle = self.wait_unknown_fault(case, count)
                    print(f"STEP3 {case}, run {attempt}: belt stopped, middle of the object at x {middle:+.3f}")
        self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
        self.spin_until(lambda: self.states[-1] == "idle", 10, "disable did not clear the fault")

    def test_05_a_good_box_is_held_first_then_the_unrecognised_one_stops_the_belt(self):
        self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
        self.park_all()
        self.build_object("small touching large", -0.57)         # its front is 7 cm behind the good box
        self.put("pkg_s1", -0.10, 0.70, 0)
        self.spin_sim(1.5)
        count = len(self.held)
        self.assertTrue(self.call(self.enable, SetBool.Request(data=True)).success)
        self.check_held(self.wait_held(count), "pkg_s1")
        self.assertTrue(self.call(self.resume, Trigger.Request()).success)
        self.spin_until(lambda: self.states[-1] != "holding", 20, "did not continue")
        middle = self.wait_unknown_fault("small touching large", count + 1)
        print(f"STEP3 queue: good box held first; after continue stopped for the object, its middle at x {middle:+.3f}")
        self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
