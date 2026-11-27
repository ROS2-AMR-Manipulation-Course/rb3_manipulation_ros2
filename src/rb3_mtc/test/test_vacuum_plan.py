"""Plan-only test of the vacuum pick-and-place on FAKE hardware (rb3_moveit_config demo.launch.py tool:=vacuum).
No Gazebo, no suction, no motion of any robot. Run: colcon test --packages-select rb3_mtc (~2 min)."""
import os
import re
import signal
import subprocess
import tempfile
import unittest

import launch
import launch_testing.actions
import pytest
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_moveit_config")
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "demo.launch.py")),
        launch_arguments={"rviz": "false", "tool": "vacuum"}.items())
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


def run_mtc(*args, timeout=400):
    r = subprocess.run(["ros2", "launch", "rb3_mtc", "vacuum_mtc.launch.py", "suction:=false", *args],
                       capture_output=True, text=True, timeout=timeout)
    return r.returncode, r.stdout + r.stderr


class TestVacuumPlan(unittest.TestCase):
    def test_all_packages_plan_into_their_zones(self):
        rc, out = run_mtc("task:=pick_place_all")
        self.assertIn("SEQUENCE placed=4 dry_run=true order=[pkg_s1,pkg_m1,pkg_l1,pkg_s2]", out)
        zones = re.findall(r"PACKAGE (\S+) \((\w+)\) -> zone (\w)", out)
        self.assertEqual([z for _, _, z in zones], ["A", "B", "C", "A"])

    def test_a_plan_keeps_the_planning_gap_from_other_boxes(self):
        """A medium box 2 cm beside the large one: no plan with the 3 cm gap, a plan with the gap set to 0, and a plan
        with the gap when the neighbour is 6 cm away. (Large: x 0.15, half length 0.175; medium half length 0.125.)"""
        for gap, box_gap, planned in ((0.02, None, False), (0.02, 0.0, True), (0.06, None, True)):
            lines = ['"/**":', "  ros__parameters:",
                     f"    object: {{pkg_m1: {{position: [{0.15 - 0.175 - gap - 0.125:.4f}, 0.7100, 0.6520], yaw: 0.05}}}}"]
            if box_gap is not None:
                lines.append(f"    box_gap: {box_gap}")
            with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
                f.write("\n".join(lines) + "\n")
            rc, out = run_mtc("task:=pick_place", "target_object:=pkg_l1", "overrides:=" + f.name, timeout=200)
            os.unlink(f.name)
            found = re.findall(r"RESULT task=full object=pkg_l1 solutions=(\d+)", out)
            self.assertTrue(found, out[-4000:])
            self.assertEqual(int(found[0]) > 0, planned, f"gap {gap}, box_gap {box_gap}: {found[0]} solutions\n{out[-3000:]}")
            self.assertIn(f"SCENE_GAP gap={0.03 if box_gap is None else box_gap:g} target=pkg_l1", out)

    def test_an_early_refusal_exits_even_on_a_busy_cpu(self):
        """The node refuses this command at once. It must also EXIT: it once waited for ever when the refusal came before
        its ROS thread had started. One busy CPU for the node and three busy loops make that order likely."""
        cpu = str(min(os.sched_getaffinity(0)))
        busy = [subprocess.Popen(["taskset", "-c", cpu, "sh", "-c", "while :; do :; done"]) for _ in range(3)]
        try:
            for attempt in range(1, 7):
                process = subprocess.Popen(
                    ["taskset", "-c", cpu, "ros2", "launch", "rb3_mtc", "vacuum_mtc.launch.py", "task:=pick_from_vision",
                     "execute:=true", "suction:=false"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                    start_new_session=True)
                try:
                    out = process.communicate(timeout=90)[0]
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    out = process.communicate()[0]
                    self.fail(f"attempt {attempt}: the node did not exit\n{out[-2000:]}")
                self.assertIn("executes in simulation only", out)
        finally:
            for b in busy:
                b.kill()
                b.wait()

    def test_unknown_zone_is_a_configuration_error(self):
        # zone letter that does not exist: configuration error (node exit code 3), not a hang
        rc, out = run_mtc("task:=pick_place", "target_object:=pkg_l1", "zone:=Z", timeout=120)
        self.assertIn("unknown zone", out)   # `ros2 launch` itself returns 0 whatever the node's exit code

    def test_pallet_package_is_not_graspable(self):
        rc, out = run_mtc("task:=pick_place", "target_object:=pkg_p_l", timeout=120)
        self.assertIn("not a graspable package", out)
