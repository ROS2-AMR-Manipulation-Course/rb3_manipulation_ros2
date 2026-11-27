"""V5a: vacuum pick-and-place PLANNED from camera measurements, Gazebo warehouse (headless) + move_group + pick-zone
stopper. 10 boxes are brought into the zone by the belt and planned; the data the planner used is compared with
Gazebo's truth (which the planner never sees). Nothing is executed: the arm must not move. SIMULATION ONLY."""
import math
import os
import re
import subprocess
import sys
import tempfile
import unittest

os.environ.setdefault("GZ_PARTITION", f"rb3_visionplan_test_{os.getpid()}")

import launch
import launch_testing.actions
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool

# the Gazebo helpers of the V4 test (rb3_vision source tree, next to this package)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "rb3_vision", "test"))
import test_pick_zone_sim as zone_test  # noqa: E402
from test_box_detector_sim import BOXES, SIZES  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    def include(package, name, **arguments):
        path = os.path.join(get_package_share_directory(package), "launch", name)
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())

    return launch.LaunchDescription([
        include("rb3_moveit_config", "sim_moveit.launch.py", world="warehouse", tool="vacuum", suction="true",
                rviz="false", headless="true"),
        include("rb3_vision", "pick_zone.launch.py"),
        launch_testing.actions.ReadyToTest()])


def run_mtc(*args):
    r = subprocess.run(["ros2", "launch", "rb3_mtc", "vacuum_mtc.launch.py", "task:=pick_from_vision",
                        "use_sim_time:=true", *args], capture_output=True, text=True, timeout=400)
    return r.stdout + r.stderr


def parsed(out, label):
    found = {}
    pattern = (label + r" (vision_\w+) class=(\w+) position=\(([^)]*)\) size=\(([^)]*)\) yaw=(\S+)")
    for name, kind, position, size, yaw in re.findall(pattern, out):
        found[name] = (kind, [float(v) for v in position.split(",")], [float(v) for v in size.split(",")], float(yaw))
    return found


def parsed_blocks(out):
    pattern = r"VISION_BLOCKED (vision_end_\w+) class=blocked position=\(([^)]*)\) size=\(([^)]*)\)"
    return {n: ([float(v) for v in p.split(",")], [float(v) for v in s.split(",")]) for n, p, s in re.findall(pattern, out)}


def parsed_blocks_of(out, tag, name=r"vision_\w+"):
    pattern = tag + " (" + name + r") class=blocked position=\(([^)]*)\) size=\(([^)]*)\)"
    return {n: ([float(v) for v in p.split(",")], [float(v) for v in s.split(",")]) for n, p, s in re.findall(pattern, out)}


def parsed_regions(out):
    return parsed_blocks_of(out, "VISION_BLOCKED", r"vision_region_\d+")


class TestVacuumVisionPlan(zone_test.TestPickZone):
    """Reuses the stopper helpers of the V4 test; its own tests are removed below."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.joints, cls.vacuum = [], []
        cls.node.create_subscription(JointState, "/joint_states", cls.joints.append, 10)
        cls.node.create_subscription(String, "/vacuum/attached", lambda m: cls.vacuum.append(m.data), 10)

    def arm(self):
        self.spin_sim(0.5)
        return dict(zip(self.joints[-1].name, self.joints[-1].position))

    def assert_arm_still(self, before):
        after = self.arm()
        self.assertLess(max(abs(after[j] - before[j]) for j in before), 0.01, "the arm moved")
        self.assertFalse(any(self.vacuum), "suction was used")

    def check_used_data(self, name, used, obstacle=False):
        """What the planner used against Gazebo's truth: V1 limits."""
        kind, position, size, yaw = used
        x, y, z, true_yaw = self.truth(name)
        true_size = SIZES[BOXES[name]]
        self.assertEqual(kind, BOXES[name])
        error = math.dist(position, (x, y, z - zone_test.BASE_Z + 0.002))       # planner adds 2 mm clearance
        size_error = max(abs(a - b) for a, b in zip(size, true_size))
        period = 90.0 if true_size[0] == true_size[1] else 180.0
        yaw_error = abs((math.degrees(yaw) - true_yaw + period / 2) % period - period / 2)
        limit = 0.012 if obstacle else zone_test.POSITION_LIMIT                  # includes the height snap to the belt
        self.assertLessEqual(error, limit, f"{name}: position used by the planner")
        self.assertLessEqual(size_error, zone_test.SIZE_LIMIT, f"{name}: size")
        self.assertLessEqual(yaw_error, zone_test.YAW_LIMIT, f"{name}: yaw")
        return error, size_error, yaw_error

    def hold(self, name, y, yaw, start, extra=()):
        self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
        self.park_all()
        self.put(name, start, y, yaw)
        for other in extra:
            self.put(*other)
        self.spin_sim(1.5)
        count = len(self.held)
        self.assertTrue(self.call(self.enable, SetBool.Request(data=True)).success)
        return self.wait_held(count)

    def test_01_settings_match_the_detector(self):
        with open(os.path.join(get_package_share_directory("rb3_mtc"), "config", "vacuum_task.yaml")) as f:
            vision = yaml.safe_load(f)["/**"]["ros__parameters"]["vision"]
        with open(os.path.join(get_package_share_directory("rb3_vision"), "config", "box_detector.yaml")) as f:
            detector = yaml.safe_load(f)["box_detector"]["ros__parameters"]
        self.assertEqual((vision["zone_x_min"], vision["zone_x_max"]),
                         (detector["pick_zone"]["x_min"], detector["pick_zone"]["x_max"]))
        self.assertEqual(vision["belt_z"], detector["belt"]["belt_z"])
        with open(os.path.join(get_package_share_directory("rb3_sim"), "worlds", "warehouse_sorting.sdf")) as f:
            pose = re.search(r'<link name="camera_link"><pose>([^<]*)</pose>', f.read()).group(1).split()
        self.assertEqual([vision["camera_x"], vision["camera_y"]], [float(pose[0]), float(pose[1])])
        self.assertAlmostEqual(vision["camera_z"], float(pose[2]) - zone_test.BASE_Z, places=6)
        self.assertEqual(vision["size_tolerance"], detector["class_tolerance"])

    def test_02_not_holding_is_rejected(self):
        self.spin_until(lambda: self.sim_now() > 0 and self.states and self.joints, 150, "not started")
        self.spin_sim(5.0)
        before = self.arm()
        out = run_mtc()
        self.assertIn("VISION_REJECTED the stopper is not holding a box (state 'idle')", out)
        self.assertNotIn("RESULT task=", out)
        self.assert_arm_still(before)

    def test_03_ten_held_boxes_are_planned_from_camera_data(self):
        before = self.arm()
        worst, counts = [0.0, 0.0, 0.0], []
        for run, (name, y, yaw, start) in enumerate(zone_test.RUNS, 1):
            self.hold(name, y, yaw, start)
            out = run_mtc()
            self.assertNotIn("VISION_REJECTED", out)
            self.assertNotIn("VISION_PLAN_OUTDATED", out)
            self.assertNotIn("EXECUTION", out)
            self.assertNotIn("SUCTION", out)
            used = parsed(out, "VISION_BOX")
            self.assertEqual(len(used), 1, out[-3000:])
            self.assertFalse(parsed(out, "VISION_OBSTACLE"), "only one box is on the belt")
            for name_, start_ in self.check_blocks(out).items():    # arm at home: nothing seen as cut off
                self.assertAlmostEqual(start_, 0.65, delta=0.001, msg=name_)
            errors = self.check_used_data(name, next(iter(used.values())))
            solutions = re.findall(r"RESULT task=full object=vision_\d+ solutions=(\d+)", out)
            self.assertTrue(solutions and int(solutions[-1]) > 0, f"run {run}: no plan\n{out[-4000:]}")
            worst = [max(a, b) for a, b in zip(worst, errors)]
            counts.append(int(solutions[-1]))
            self.assertEqual(self.states[-1], "holding")
            print(f"V5a run {run:2d} {name} yaw {yaw:4d} y {y:.2f}: {solutions[-1]} solutions; planner data error "
                  f"position {errors[0] * 1000:.1f} mm, size {errors[1] * 1000:.1f} mm, yaw {errors[2]:.1f} deg")
        self.assert_arm_still(before)
        print(f"V5a 10/10 planned (solutions {min(counts)}..{max(counts)}), arm did not move; worst position "
              f"{worst[0] * 1000:.1f} mm, size {worst[1] * 1000:.1f} mm, yaw {worst[2]:.1f} deg")

    def test_04_other_boxes_become_obstacles(self):
        # a medium box in the zone, one box on each side of it on the belt. The belt moves them about 0.30 m. Both must
        # stay completely visible: near the belt ends the camera image cuts boxes off (docs/vision_box_tracking.md)
        self.hold("pkg_m1", 0.70, 0, -0.30, extra=[("pkg_s1", -0.58, 0.70, 0), ("pkg_l1", 0.10, 0.70, 0)])
        for n in ("pkg_s1", "pkg_m1", "pkg_l1"):
            x = self.truth(n)[0]
            self.assertLess(abs(x) + SIZES[BOXES[n]][0] / 2, 0.62, f"test setup: {n} is not completely visible")
            print(f"V5a neighbours setup: {n} true centre x {x:+.3f}, front edge {x + SIZES[BOXES[n]][0] / 2:+.3f}")
        before = self.arm()
        out = run_mtc()
        used, obstacles = parsed(out, "VISION_BOX"), parsed(out, "VISION_OBSTACLE")
        self.assertEqual(len(used), 1, out[-3000:])
        self.check_used_data("pkg_m1", next(iter(used.values())))
        self.assertEqual(len(obstacles), 2, obstacles)
        for data in obstacles.values():
            name = "pkg_s1" if data[0] == "small" else "pkg_l1"
            self.check_used_data(name, data, obstacle=True)
        solutions = re.findall(r"RESULT task=full object=vision_\d+ solutions=(\d+)", out)
        self.assertTrue(solutions and int(solutions[-1]) > 0, out[-4000:])
        self.assert_arm_still(before)
        print(f"V5a neighbours: 2 obstacles from the camera, {solutions[-1]} solutions")

    def check_blocks(self, out):
        """{name: distance from x = 0 at which the end block starts}"""
        blocks = parsed_blocks(out)
        self.assertEqual(set(blocks), {"vision_end_neg", "vision_end_pos"}, out[-3000:])
        return {name: abs(position[0]) - size[0] / 2 for name, (position, size) in blocks.items()}

    def test_04b_boxes_cut_off_at_the_belt_ends_are_covered(self):
        """Large boxes lying across the edge of what the camera sees: the end blocks must cover every part of them
        between the rails, as far towards the middle as they really reach."""
        self.hold("pkg_s1", 0.70, 0, -0.45)
        before = self.arm()
        for x, yaw in ((0.50, 0), (0.55, 0), (0.649, 0), (0.55, 40), (-0.55, 0), (-0.649, 0), (-0.55, 70)):
            self.put("pkg_l1", x, 0.70, yaw)
            self.spin_sim(2.0)
            out = run_mtc()
            self.assertNotIn("VISION_REJECTED", out)
            tx, _, _, tyaw = self.truth("pkg_l1")
            self.assertAlmostEqual(tx, x, delta=0.01, msg="test setup: box not where it was put")
            size = SIZES[BOXES["pkg_l1"]]
            half = zone_test.half_x(size, tyaw)
            near = abs(tx) - half                          # the box's edge nearest to the middle
            blocks = self.check_blocks(out)
            start = blocks["vision_end_pos" if x > 0 else "vision_end_neg"]
            as_box = [d for d in parsed(out, "VISION_OBSTACLE").values() if d[0] != "small"]
            if as_box:                                     # seen completely: then it must be measured correctly
                self.check_used_data("pkg_l1", as_box[0], obstacle=True)
                self.assertLessEqual(abs(tx) + half, 0.67, "a box reaching out of view was passed on as complete")
                how = "complete box"
            else:
                self.assertLessEqual(start, near + 0.005, f"x {x} yaw {yaw}: part of the box is not covered")
                self.assertGreaterEqual(start, min(near, 0.65) - 0.04, "the block is far larger than needed")
                how = f"end block from {start:.3f} (box edge {near:.3f})"
            solutions = re.findall(r"RESULT task=full object=vision_\d+ solutions=(\d+)", out)
            self.assertTrue(solutions and int(solutions[-1]) > 0, f"no plan with the blocks\n{out[-4000:]}")
            print(f"V5a2 large box x {tx:+.3f} yaw {yaw:2d}: {how}; {solutions[-1]} solutions")
        self.assert_arm_still(before)

    def uncovered(self, out, name):
        """Share of this box (Gazebo truth; sampled, 12 mm in from its sides and below its top) that lies in NO obstacle
        given to the planner: measured boxes, unrecognised and hidden-space blocks."""
        x, y, z, yaw = self.truth(name)
        size = SIZES[BOXES[name]]
        a = math.radians(yaw)
        shapes = [(p, s, 0.0) for p, s in parsed_blocks_of(out, "VISION_BLOCKED").values()]
        shapes += [(d[1], d[2], d[3]) for tag in ("VISION_OBSTACLE", "VISION_HIDDEN") for d in parsed(out, tag).values()]

        def inside(px, py, pz):
            for position, extent, turn in shapes:
                dx, dy = px - position[0], py - position[1]
                if (abs(math.cos(turn) * dx + math.sin(turn) * dy) <= extent[0] / 2
                        and abs(-math.sin(turn) * dx + math.cos(turn) * dy) <= extent[1] / 2
                        and abs(pz - position[2]) <= extent[2] / 2):
                    return True
            return False

        hu, hv = size[0] / 2 - 0.012, size[1] / 2 - 0.012
        low = z - zone_test.BASE_Z - size[2] / 2 + 0.012
        samples = [(x + math.cos(a) * u - math.sin(a) * v, y + math.sin(a) * u + math.cos(a) * v, low + w)
                   for u in (hu * (i / 7 - 1) for i in range(15)) for v in (hv * (i / 7 - 1) for i in range(15))
                   for w in ((size[2] - 0.024) * i / 6 for i in range(7))]
        return sum(not inside(*p) for p in samples) / len(samples)

    def test_04c_stacked_and_touching_boxes_are_covered(self):
        self.hold("pkg_s1", 0.70, 0, -0.45)
        before = self.arm()
        out = run_mtc()
        self.assertFalse(parsed_regions(out), "a single box must not give unrecognised objects")
        # {case: (boxes, a plan is expected)}. Touching: the large box is placed 5 cm from the held small one (wherever
        # the belt stopped it). It is 10 cm taller, and with the 3 cm planning gap the tool has no path to the grasp.
        near = self.truth("pkg_s1")[0] + 0.075 + 0.05 + 0.175
        cases = {
            "small stacked on large": ([("pkg_l1", 0.35, 0.75 + 0.125 + 0.002), ("pkg_s2", 0.37, 0.75 + 0.25 + 0.077)],
                                       True),
            "small touching large": ([("pkg_l1", near, 0.75 + 0.125 + 0.002), ("pkg_s2", near + 0.2505, 0.75 + 0.077)],
                                     False)}
        for label, (layout, planned) in cases.items():
            for i, name in enumerate(("pkg_l1", "pkg_s2", "pkg_m1")):
                zone_test.set_pose(name, 3.0 + 0.8 * i, 3.0, 0.2)
            self.spin_sim(1.0)
            for name, x, z in layout:
                zone_test.set_pose(name, x, 0.70, z)
                self.spin_sim(0.5)
            self.spin_sim(2.0)
            for name, x, z in layout:                       # test setup: still where they were put
                self.assertLess(math.dist(self.truth(name)[:3], (x, 0.70, z)), 0.012, f"{label}: {name} moved")
            out = run_mtc()
            self.assertNotIn("VISION_REJECTED", out)
            for name, _, _ in layout:
                missing = self.uncovered(out, name)
                self.assertEqual(missing, 0, f"{label}: {missing:.1%} of {name} is in no obstacle\n{out[-4000:]}")
            regions = parsed_regions(out)
            solutions = re.findall(r"RESULT task=full object=vision_\d+ solutions=(\d+)", out)
            self.assertIn("SCENE_GAP gap=0.03 ", out)
            self.assertTrue(solutions, out[-4000:])
            self.assertEqual(int(solutions[-1]) > 0, planned, f"{label}: {solutions[-1]} solutions\n{out[-4000:]}")
            self.assertNotIn("EXECUTION", out)
            print(f"V5b {label}: both fully inside obstacles ({len(regions)} unrecognised region(s), "
                  f"{len(parsed(out, 'VISION_OBSTACLE'))} measured obstacle(s)); {solutions[-1]} solutions")
        self.assert_arm_still(before)

    def test_04d_spacing_next_to_the_held_box(self):
        """A lower box 2 cm beside the held large box is partly hidden behind it: refused. 10 cm beside it: planned,
        and the whole neighbour lies inside the obstacles."""
        self.hold("pkg_l1", 0.70, 0, -0.45)
        before = self.arm()
        for gap, allowed in ((0.02, False), (0.10, True)):
            zone_test.set_pose("pkg_s2", 3.0, 3.0, 0.2)
            self.spin_sim(1.0)
            x = self.truth("pkg_l1")[0] + 0.35 / 2 + gap + 0.15 / 2
            zone_test.set_pose("pkg_s2", x, 0.70, 0.75 + 0.077)
            self.spin_sim(2.5)
            self.assertLess(abs(self.truth("pkg_s2")[0] - x), 0.012, "setup: the neighbour moved")
            out = run_mtc()
            if not allowed:
                reason = re.search(r"VISION_REJECTED (.*)", out)
                self.assertTrue(reason, out[-4000:])
                self.assertRegex(reason.group(1), "strip the held box hides|unrecognised is at the held box")
                self.assertNotIn("RESULT task=", out)
                print(f"V5b spacing {gap * 100:.0f} cm: refused ({reason.group(1)[:90]})")
            else:
                self.assertNotIn("VISION_REJECTED", out)
                solutions = re.findall(r"RESULT task=full object=vision_\d+ solutions=(\d+)", out)
                self.assertTrue(solutions and int(solutions[-1]) > 0, out[-4000:])
                self.assertEqual(self.uncovered(out, "pkg_s2"), 0, out[-4000:])
                print(f"V5b spacing {gap * 100:.0f} cm: planned ({solutions[-1]} solutions), neighbour inside obstacles")
        self.assert_arm_still(before)

    def test_05_execution_is_refused_and_bad_data_rejected(self):
        self.hold("pkg_s1", 0.70, 0, -0.45)
        before = self.arm()
        # execution is only allowed with simulated time AND suction (this plan-only test never lets it execute)
        for guard in (["execute:=true", "suction:=false"], ["execute:=true", "use_sim_time:=false"]):
            out = run_mtc(*guard)
            self.assertIn("executes in simulation only", out, guard)
            self.assertNotIn("RESULT task=", out)
            self.assertNotIn("EXECUTION", out)
        # the same held box, but rules it cannot meet: it must be rejected, not planned from the scene file
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
            f.write('"/**":\n  ros__parameters:\n    vision:\n      zone_x_min: 0.10\n')
        out = run_mtc(f"overrides:={f.name}")
        os.unlink(f.name)
        self.assertIn("VISION_REJECTED the box is not completely inside the pick zone", out)
        self.assertNotIn("RESULT task=", out)
        # the belt moved on: the latched box is old and the state is no longer holding
        self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
        out = run_mtc()
        self.assertIn("VISION_REJECTED the stopper is not holding a box", out)
        self.assertNotIn("RESULT task=", out)
        self.assert_arm_still(before)
        print("V5a refused: execution without sim time or suction, box outside the zone rules, state no longer holding")


for _inherited in [n for n in dir(zone_test.TestPickZone) if n.startswith("test_")]:
    if _inherited not in TestVacuumVisionPlan.__dict__:
        setattr(TestVacuumVisionPlan, _inherited, None)
del _inherited
