"""Plan-only test of the vacuum pick-and-place on FAKE hardware (rb3_moveit_config demo.launch.py tool:=vacuum).
No Gazebo, no suction, no motion of any robot. Run: colcon test --packages-select rb3_vacuum_mtc (~2 min)."""
import os
import re
import subprocess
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
    r = subprocess.run(["ros2", "launch", "rb3_vacuum_mtc", "vacuum_mtc.launch.py", "suction:=false", *args],
                       capture_output=True, text=True, timeout=timeout)
    return r.returncode, r.stdout + r.stderr


class TestVacuumPlan(unittest.TestCase):
    def test_all_packages_plan_into_their_zones(self):
        rc, out = run_mtc("task:=pick_place_all")
        self.assertIn("SEQUENCE placed=4 dry_run=true order=[pkg_s1,pkg_m1,pkg_l1,pkg_s2]", out)
        zones = re.findall(r"PACKAGE (\S+) \((\w+)\) -> zone (\w)", out)
        self.assertEqual([z for _, _, z in zones], ["A", "B", "C", "A"])

    def test_unknown_zone_is_a_configuration_error(self):
        # zone letter that does not exist: configuration error (node exit code 3), not a hang
        rc, out = run_mtc("task:=pick_place", "target_object:=pkg_l1", "zone:=Z", timeout=120)
        self.assertIn("unknown zone", out)   # `ros2 launch` itself returns 0 whatever the node's exit code

    def test_pallet_package_is_not_graspable(self):
        rc, out = run_mtc("task:=pick_place", "target_object:=pkg_p_l", timeout=120)
        self.assertIn("not a graspable package", out)
