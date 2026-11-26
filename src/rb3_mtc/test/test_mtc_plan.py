"""MTC plan-only tests on FAKE hardware (no Gazebo, no robot): home task and pick task, success and failure cases."""
import os
import re
import subprocess
import tempfile
import unittest

import launch
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from moveit_msgs.srv import GetPlanningScene


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_moveit_config")
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "demo.launch.py")),
        launch_arguments={"rviz": "false"}.items())
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


def run_mtc(task, obj="red_cube", overrides="", timeout=150):
    cmd = ["ros2", "launch", "rb3_mtc", "mtc.launch.py", f"task:={task}", f"target_object:={obj}"]
    if overrides:
        cmd.append(f"overrides:={overrides}")
    out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    text = out.stdout + out.stderr
    m = re.search(r"RESULT task=(\S+) object=(\S*) solutions=(\d+) error_code=(-?\d+)", text)
    return (int(m.group(3)) if m else None), text


def explanation(text):
    tail = text.split("FAILURE_EXPLANATION:")[-1]
    return " | ".join(l.split("] ", 1)[-1].strip() for l in tail.splitlines() if "(0/" in l or "Failing" in l)[:300]


def override_file(body):
    f = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
    f.write("mtc:\n  ros__parameters:\n" + body)
    f.close()
    return f.name


class TestMtcPlan(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("mtc_test_wait")
        cli = cls.node.create_client(GetPlanningScene, "/get_planning_scene")
        assert cli.wait_for_service(timeout_sec=120.0), "move_group not up"
        end = rclpy.clock.Clock().now().nanoseconds + 8_000_000_000
        while rclpy.clock.Clock().now().nanoseconds < end:   # let joint states and controllers settle
            rclpy.spin_once(cls.node, timeout_sec=0.1)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_01_home_task(self):
        n, text = run_mtc("home")
        print(f"home task solutions: {n}")
        self.assertNotIn("EXECUTION", text, "the shipped settings must be plan-only")  # run without any override
        self.assertIsNotNone(n, text[-1500:])
        self.assertGreater(n, 0, text[-1500:])

    def test_02_pick_task_plans(self):
        for obj in ("red_cube", "blue_cube", "yellow_cube"):
            n, text = run_mtc("pick", obj)
            print(f"pick {obj}: solutions {n}")
            self.assertIsNotNone(n, text[-2000:])
            self.assertGreater(n, 0, text[-2500:])
            self.assertIn("BEST_COST", text)

    def test_03_unreachable_object_fails_with_explanation(self):
        ov = override_file("    object:\n      red_cube:\n        position: [2.5, 0.0, 0.425]\n")
        n, text = run_mtc("pick", "red_cube", ov)
        print(f"pick unreachable cube (2.5 m): solutions {n}; explanation: {explanation(text)}")
        self.assertEqual(n, 0, text[-2000:])
        self.assertIn("FAILURE_EXPLANATION", text)
        self.assertRegex(text, r"(?i)(ik|fail|no)")

    def test_04_object_inside_table_fails(self):
        ov = override_file("    object:\n      red_cube:\n        position: [0.45, -0.2, 0.39]\n")
        n, text = run_mtc("pick", "red_cube", ov)
        print(f"pick cube sunk into the table: solutions {n}; explanation: {explanation(text)}")
        self.assertEqual(n, 0, text[-2000:])

    def test_05_gripper_too_narrow_fails(self):
        ov = override_file("    object:\n      red_cube:\n        size: [0.12, 0.12, 0.05]\n")
        n, text = run_mtc("pick", "red_cube", ov)
        print(f"pick 12 cm cube (open gripper 9 cm): solutions {n}; explanation: {explanation(text)}")
        self.assertEqual(n, 0, text[-2000:])

    def test_06_unknown_object_reports_error(self):
        n, text = run_mtc("pick", "green_cube")
        print(f"unknown object: {text.count('ERROR:')} error line(s)")
        self.assertIsNone(n)
        self.assertIn("target_object 'green_cube' is not in the 'objects' parameter", text)

    def test_07_repeatability(self):
        results = [run_mtc("pick", "blue_cube")[0] for _ in range(10)]
        print(f"10 repeated pick plans (blue_cube): solutions {results}")
        self.assertTrue(all(r and r > 0 for r in results), results)

    def test_08_pick_and_place_plans(self):
        n, text = run_mtc("pick_place", "red_cube")
        print(f"pick_place red_cube (plan-only): solutions {n}")
        self.assertIsNotNone(n, text[-2000:])
        self.assertGreater(n, 0, text[-2500:])

    def test_09_place_target_outside_box_reach_fails(self):
        ov = override_file("    place:\n      slot:\n        red_cube: [2.5, 0.0, 0.4365]\n")
        n, text = run_mtc("pick_place", "red_cube", ov)
        print(f"pick_place with the place target 2.5 m away: solutions {n}; explanation: {explanation(text)}")
        self.assertEqual(n, 0, text[-2000:])
        self.assertIn("FAILURE_EXPLANATION", text)

    def run_sequence(self, overrides=""):
        cmd = ["ros2", "launch", "rb3_mtc", "mtc.launch.py", "task:=pick_place_all"]
        if overrides:
            cmd.append(f"overrides:={overrides}")
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=400)
        text = out.stdout + out.stderr
        m = re.search(r"SEQUENCE placed=(\d+)/(\d+) dry_run=(\w+) order=\[([^\]]*)\]", text)
        return m, text

    def test_10_sequence_dry_run_plans_all_three(self):
        m, text = self.run_sequence()
        print(f"pick_place_all dry run: {m.group(0) if m else None}")
        self.assertIsNotNone(m, text[-2000:])
        self.assertEqual((m.group(1), m.group(2), m.group(3)), ("3", "3", "true"), text[-2500:])
        self.assertEqual(m.group(4), "red_cube,blue_cube,yellow_cube")

    def test_11_sequence_stops_at_first_failure(self):
        ov = override_file("    place:\n      slot:\n        blue_cube: [2.5, 0.0, 0.4365]\n")
        m, text = self.run_sequence(ov)
        print(f"pick_place_all with an unreachable blue slot: {m.group(0) if m else None}")
        self.assertIsNotNone(m, text[-2000:])
        self.assertEqual((m.group(1), m.group(4)), ("1", "red_cube"), text[-2500:])
        self.assertNotIn("object=yellow_cube", text)
