"""Drawing world (rb3_drawing.sdf): table, board and an ISO A2 sheet with the marker tool. Simulation only."""
import os
import time
import unittest
import xml.etree.ElementTree as ET

os.environ.setdefault("GZ_PARTITION", f"rb3_drawing_test_{os.getpid()}")

import launch  # noqa: E402
import launch_testing.actions  # noqa: E402
import pytest  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node as GzNode  # noqa: E402
from launch.actions import IncludeLaunchDescription  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402

WORLD = os.path.join(get_package_share_directory("rb3_sim"), "worlds", "rb3_drawing.sdf")


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_sim")
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "drawing.launch.py")),
        launch_arguments={"headless": "true"}.items())
    return launch.LaunchDescription([sim, launch_testing.actions.ReadyToTest()])


class TestDrawing(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.names = set()
        cls.gz = GzNode()
        cls.gz.subscribe(Pose_V, "/world/rb3_drawing/pose/info", cls._on)

    @classmethod
    def _on(cls, msg):
        cls.names.update(p.name for p in msg.pose)

    def test_d01_models_present(self):
        end = time.time() + 120.0
        want = {"table", "drawing_board", "paper_a2", "rb3"}
        while time.time() < end and not want <= self.names:
            time.sleep(0.5)
        self.assertTrue(want <= self.names, f"missing {want - self.names}")

    def test_d02_sheet_is_a2_landscape(self):
        root = ET.parse(WORLD).getroot()
        model = next(m for m in root.iter("model") if m.get("name") == "paper_a2")
        coll = next(c for c in model.iter("collision") if c.get("name") == "sheet_c")
        sx, sy, sz = (float(v) for v in coll.find("geometry/box/size").text.split())
        print(f"sheet {sx * 1000:.0f} x {sy * 1000:.0f} x {sz * 1000:.0f} mm")
        self.assertAlmostEqual(sx, 0.420, places=4)   # ISO A2: 420 x 594 mm
        self.assertAlmostEqual(sy, 0.594, places=4)
