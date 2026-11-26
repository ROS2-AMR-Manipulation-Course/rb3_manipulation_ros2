"""V1: still boxes on the warehouse belt, measured by box_detector in Gazebo (headless). The detector reads only the
camera; this test compares its output with Gazebo's true box poses. SIMULATION ONLY."""
import math
import os
import re
import subprocess
import time
import unittest

import launch
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from vision_msgs.msg import Detection3DArray

WORLD = "warehouse_sorting"
SPAWN_Z = 0.20                      # link0 height in the warehouse world
BELT_TOP = 0.75                     # world
ZONE = (-0.25, 0.25)
FRAMES = 10                         # every one of these frames must meet the limits
SIZES = {"small": (0.15, 0.15, 0.15), "medium": (0.25, 0.20, 0.20), "large": (0.35, 0.25, 0.25)}
BOXES = {"pkg_s1": "small", "pkg_m1": "medium", "pkg_l1": "large", "pkg_s2": "small"}
# model: (x, y, yaw deg); footprints at least 3 cm apart and clear of the pick-zone and searched-area limits
LAYOUTS = {
    "A": {"pkg_s1": (-0.55, 0.70, 45), "pkg_m1": (-0.30, 0.70, 90), "pkg_l1": (0.05, 0.70, 0),
          "pkg_s2": (0.45, 0.68, 20)},
    "B": {"pkg_l1": (-0.40, 0.70, 30), "pkg_m1": (0.02, 0.70, -45), "pkg_s1": (0.34, 0.72, 10),
          "pkg_s2": (0.57, 0.68, -30)},
    "C": {"pkg_m1": (-0.48, 0.71, 170), "pkg_s1": (-0.15, 0.70, 0), "pkg_s2": (0.13, 0.70, -10),
          "pkg_l1": (0.45, 0.70, 80)},
}


@pytest.mark.launch_test
def generate_test_description():
    def include(package, name, **arguments):
        path = os.path.join(get_package_share_directory(package), "launch", name)
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())

    return launch.LaunchDescription([include("rb3_sim", "sim.launch.py", world="warehouse", headless="true"),
                                     include("rb3_vision", "box_detector.launch.py"),
                                     launch_testing.actions.ReadyToTest()])


def field(block, key, default=0.0):
    m = re.search(r"\b" + key + r": ([-\d.e+]+)", block)
    return float(m.group(1)) if m else default


def true_boxes():
    """{model: (x, y, z in link0, yaw)} from Gazebo."""
    text = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", f"/world/{WORLD}/pose/info"],
                          capture_output=True, text=True, timeout=30).stdout
    found = {}
    for block in re.findall(r"pose \{(.*?)\n\}", text, re.S):
        name = re.search(r'name: "([^"]+)"', block)
        if not name or name.group(1) not in BOXES:
            continue
        p = re.search(r"position \{(.*?)\}", block, re.S).group(1)
        q = re.search(r"orientation \{(.*?)\}", block, re.S).group(1)
        x, y, z, w = (field(q, k) for k in "xyzw")
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        found[name.group(1)] = (field(p, "x"), field(p, "y"), field(p, "z") - SPAWN_Z, yaw)
    return found


def set_pose(name, x, y, z, yaw=0.0):
    a = math.radians(yaw)
    request = (f'name: "{name}" position {{x: {x} y: {y} z: {z}}} '
               f'orientation {{z: {math.sin(a / 2):.6f} w: {math.cos(a / 2):.6f}}}')
    subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/set_pose", "--reqtype", "gz.msgs.Pose", "--reptype",
                    "gz.msgs.Boolean", "--timeout", "3000", "--req", request],
                   check=True, capture_output=True, timeout=30)


def move(layout):
    # park every box far outside the cell first: placing one box into another makes the physics throw them apart
    for i, name in enumerate(layout):
        set_pose(name, 3.0 + 0.8 * i, 3.0, 0.2)
    time.sleep(1.0)
    for name, (x, y, yaw) in layout.items():
        set_pose(name, x, y, BELT_TOP + SIZES[BOXES[name]][2] / 2 + 0.002, yaw)


class TestBoxDetector(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("box_detector_test")
        cls.every, cls.zone = [], {}
        cls.node.create_subscription(Detection3DArray, "/vision/boxes", cls.every.append, 50)
        cls.node.create_subscription(
            Detection3DArray, "/vision/boxes_in_pick_zone",
            lambda m: cls.zone.__setitem__((m.header.stamp.sec, m.header.stamp.nanosec), m), 50)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def frames(self):
        """FRAMES new detection messages."""
        self.every.clear()
        end = time.time() + 120
        while len(self.every) < FRAMES and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertGreaterEqual(len(self.every), FRAMES, "no detections from box_detector")
        frames = self.every[:FRAMES]
        self.spin(1.0)  # let the pick-zone messages of the same frames arrive
        return frames

    def check(self, label):
        truth = true_boxes()
        self.assertEqual(set(truth), set(BOXES))
        worst = [0.0, 0.0, 0.0]
        for message in self.frames():
            self.assertEqual(message.header.frame_id, "link0")
            self.assertEqual(len(message.detections), len(BOXES), f"{label}: {message}")
            matched = set()
            for d in message.detections:
                c, q = d.bbox.center.position, d.bbox.center.orientation
                name = min(truth, key=lambda n: math.hypot(truth[n][0] - c.x, truth[n][1] - c.y))
                matched.add(name)
                x, y, z, yaw = truth[name]
                kind = BOXES[name]
                size = (d.bbox.size.x, d.bbox.size.y, d.bbox.size.z)
                size_error = max(abs(a - b) for a, b in zip(size, SIZES[kind]))
                position_error = math.dist((c.x, c.y, c.z), (x, y, z))
                period = 90.0 if kind == "small" else 180.0
                measured = math.degrees(2 * math.atan2(q.z, q.w))
                yaw_error = abs((measured - math.degrees(yaw) + period / 2) % period - period / 2)
                what = f"{label} {name}: size {size}, position error {position_error:.4f}, yaw error {yaw_error:.2f}"
                self.assertLessEqual(size_error, 0.02, what)
                self.assertLessEqual(position_error, 0.01, what)
                self.assertLessEqual(yaw_error, 5.0, what)
                self.assertEqual(d.results[0].hypothesis.class_id, kind, what)
                worst = [max(a, b) for a, b in zip(worst, (size_error, position_error, yaw_error))]
            self.assertEqual(matched, set(BOXES), label)
            # pick zone: exactly the boxes whose true footprint is inside
            expected = set()
            for name, (x, _, _, yaw) in truth.items():
                length, width, _ = SIZES[BOXES[name]]
                half = abs(length / 2 * math.cos(yaw)) + abs(width / 2 * math.sin(yaw))
                if x - half >= ZONE[0] and x + half <= ZONE[1]:
                    expected.add(name)
            stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
            self.assertIn(stamp, self.zone, label)
            got = {min(truth, key=lambda n: abs(truth[n][0] - d.bbox.center.position.x))
                   for d in self.zone[stamp].detections}
            self.assertEqual(got, expected, f"{label}: pick zone")
        print(f"V1 {label}: {FRAMES} frames, worst size error {worst[0] * 1000:.1f} mm, "
              f"position {worst[1] * 1000:.1f} mm, yaw {worst[2]:.1f} deg, in zone {sorted(expected)}")

    def test_still_boxes(self):
        self.frames()      # the camera and detector are up
        self.spin(3.0)     # boxes settled
        self.check("start layout")
        for label, layout in LAYOUTS.items():
            move(layout)
            self.spin(3.0)
            truth = true_boxes()
            for name, (x, y, yaw) in layout.items():  # the boxes really are where this layout puts them
                tx, ty, _, tyaw = truth[name]
                turn = abs((math.degrees(tyaw) - yaw + 180) % 360 - 180)
                self.assertTrue(math.hypot(tx - x, ty - y) < 0.02 and turn < 3.0, f"setup {label} {name}: {truth[name]}")
            self.check(f"layout {label}")
