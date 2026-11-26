"""Marker tool reaches the whole A2 sheet in the drawing world (Gazebo). Simulation only; no real robot."""
import os
import sys
import unittest

os.environ.setdefault("GZ_PARTITION", f"rb3_drawing_reach_{os.getpid()}")

import launch  # noqa: E402
import launch_testing.actions  # noqa: E402
import pytest  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch.actions import IncludeLaunchDescription  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tool_checks import ToolChecks  # noqa: E402
from pose_goals import PoseGoalMixin  # noqa: E402

CENTRE = (0.50, 0.0)
PAPER_TOP = 0.422          # table 0.40 + board 0.02 + sheet 0.002
HOVER = PAPER_TOP + 0.012  # pen tip 12 mm above the paper
HALF = (0.21, 0.297)       # A2 half sides (x, y)
INSET = 0.03
SEED = [0.0, 0.3, 0.0, 0.2, 0.0, 0.0]   # IK start (the zero pose is a singular start for KDL)


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_moveit_config")
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim_moveit.launch.py")),
        launch_arguments={"rviz": "false", "headless": "true", "world": "rb3_drawing.sdf", "tool": "marker"}.items())
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


class TestDrawingReach(PoseGoalMixin, ToolChecks, unittest.TestCase):
    TOOL = "marker"

    @classmethod
    def setUpClass(cls):
        cls.setup_node()

    @classmethod
    def tearDownClass(cls):
        cls.teardown_node()

    def setUp(self):
        self.wait_ready()
        self.add_box("table_top", (0.8, 1.0, 0.04), (0.6, 0.0, 0.38))
        self.add_box("drawing_board", (0.50, 0.68, 0.02), (CENTRE[0], CENTRE[1], 0.41))
        self.add_box("paper_a2", (0.42, 0.594, 0.002), (CENTRE[0], CENTRE[1], 0.421))

    def test_r01_whole_sheet_is_reachable_by_ik(self):
        """Tool-down IK exists on a 5 x 5 grid over the sheet (corners inset 30 mm). Geometry only: no collision check
        (with the table and board in the scene the IK service finds few solutions, see docs/drawing_world.md)."""
        xs = [HALF[0] - INSET - i * (HALF[0] - INSET) / 2 for i in range(5)]
        ys = [HALF[1] - INSET - j * (HALF[1] - INSET) / 2 for j in range(5)]
        missing = [(CENTRE[0] + dx, CENTRE[1] + dy) for dx in xs for dy in ys
                   if self.ik_solution((CENTRE[0] + dx, CENTRE[1] + dy, HOVER), seed=SEED, avoid_collisions=False) is None]
        print(f"IK grid 25 points over the A2 sheet, unreachable: {missing}")
        self.assertEqual(missing, [])

    def test_r02_pen_moves_to_the_centre(self):
        target = (CENTRE[0], CENTRE[1], HOVER)
        res = self.pose_goal(target, tol=0.002)
        self.assertEqual(res.error_code.val, 1, f"cannot reach {target}")
        self.spin_until(lambda: False, 3.0)   # let the Gazebo arm settle
        tip = self.link_position("tool_tcp", self.current())
        err = max(abs(a - b) for a, b in zip(tip, target))
        print(f"pen tip at {tuple(round(v, 4) for v in tip)}, target error {err * 1000:.1f} mm")
        self.assertLess(err, 0.015)
        self.assertGreater(tip[2], PAPER_TOP + 0.002, "pen tip touching the sheet")
