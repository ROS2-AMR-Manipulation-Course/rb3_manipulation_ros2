"""PLACEHOLDER vacuum suction in Gazebo (tool:=vacuum): pick a cube, lift, move, release. Simulation only."""
import math
import os
import sys
import unittest

# own Gazebo transport partition so another simulation on this machine cannot see these topics
os.environ.setdefault("GZ_PARTITION", f"rb3_vacuum_test_{os.getpid()}")

import launch  # noqa: E402
import launch_testing.actions  # noqa: E402
import pytest  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch.actions import IncludeLaunchDescription  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vacuum_checks import VacuumBase  # noqa: E402

BLUE = (0.45, 0.0, 0.4255)   # cube_blue start (rb3_pick_place.sdf), 5 cm cube on the table
FACE = BLUE[2] + 0.025        # top face height


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_moveit_config")
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim_moveit.launch.py")),
        launch_arguments={"rviz": "false", "headless": "true", "world": "rb3_pick_place.sdf",
                          "tool": "vacuum"}.items())
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


class TestVacuum(VacuumBase, unittest.TestCase):
    exec_tol = 3e-2

    @classmethod
    def setUpClass(cls):
        cls.setup_node()

    @classmethod
    def tearDownClass(cls):
        cls.teardown_node()

    def settle(self, seconds=1.5):
        self.spin_until(lambda: False, seconds)

    def test_v01_no_seal_when_far_away(self):
        self.wait_vacuum()
        self.add_table()
        self.settle(6.0)   # the node first releases the plugin's start-up attachment
        start = self.cubes["cube_blue"]
        res = self.set_suction(True)
        self.assertFalse(res.success, res.message)
        self.assertIn("no seal", res.message)
        self.assertEqual(self.held, "")
        self.assertFalse(self.on)
        self.assertLess(self.cube_dist("cube_blue", BLUE), 0.01, f"cube moved at start: {start}")

    def test_v02_pick_lift_move_release(self):
        self.wait_vacuum()
        self.add_table()
        for z in (0.60, FACE + 0.003):
            res = self.pose_goal((BLUE[0], BLUE[1], z))
            self.assertEqual(res.error_code.val, 1, f"move to z={z} failed")
            self.settle()
        res = self.set_suction(True)
        self.assertTrue(res.success, res.message)
        self.settle()
        self.assertEqual(self.held, "cube_blue")
        self.assertTrue(self.on)
        # lift: the cube follows
        res = self.pose_goal((BLUE[0], BLUE[1], 0.60))
        self.assertEqual(res.error_code.val, 1)
        self.settle(2.0)
        rise = self.cubes["cube_blue"][2] - BLUE[2]
        print(f"cube rise after lift: {rise:.3f} m")
        self.assertGreater(rise, 0.10)
        # other cubes stay on the table
        self.assertLess(abs(self.cubes["cube_red"][2] - BLUE[2]), 0.01)
        self.assertLess(abs(self.cubes["cube_yellow"][2] - BLUE[2]), 0.01)
        # carry it sideways and put it down
        for xyz in ((BLUE[0], 0.10, 0.60), (BLUE[0], 0.10, FACE + 0.003)):
            res = self.pose_goal(xyz)
            self.assertEqual(res.error_code.val, 1, f"move to {xyz} failed")
            self.settle()
        res = self.set_suction(False)
        self.assertTrue(res.success, res.message)
        self.settle(2.0)
        self.assertEqual(self.held, "")
        self.assertFalse(self.on)
        x, y, z = self.cubes["cube_blue"]
        print(f"cube after release: ({x:.3f}, {y:.3f}, {z:.3f})")
        self.assertLess(math.dist((x, y), (BLUE[0], 0.10)), 0.02)
        self.assertLess(abs(z - BLUE[2]), 0.01)   # resting on the table again
        # lift away: the released cube stays
        res = self.pose_goal((BLUE[0], 0.10, 0.60))
        self.assertEqual(res.error_code.val, 1)
        self.settle()
        self.assertLess(abs(self.cubes["cube_blue"][2] - BLUE[2]), 0.01)

    def test_v03_release_with_nothing_held(self):
        self.wait_vacuum()
        res = self.set_suction(False)
        self.assertTrue(res.success, res.message)
