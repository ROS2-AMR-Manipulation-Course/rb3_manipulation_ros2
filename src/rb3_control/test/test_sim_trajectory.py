"""Trajectory tests in GAZEBO (headless, empty world). Simulation only."""
import os
import sys
import unittest

import launch
import launch_testing.actions
import pytest
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from trajectory_checks import TrajectoryChecks  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_sim")
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim.launch.py")),
        launch_arguments={"headless": "true", "world": "rb3_empty.sdf"}.items())
    return launch.LaunchDescription([sim, launch_testing.actions.ReadyToTest()])


class TestSim(TrajectoryChecks, unittest.TestCase):
    final_tol = 2e-2     # equals the configured goal tolerance
    hold_tol = 1e-3
    hold_seconds = 30
    max_tracking_error = 0.1  # equals the configured trajectory tolerance

    @classmethod
    def setUpClass(cls):
        cls.setup_node(use_sim_time=True)

    @classmethod
    def tearDownClass(cls):
        cls.teardown_node()
