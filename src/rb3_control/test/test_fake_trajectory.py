"""Trajectory tests on FAKE hardware (mock_components). No real driver involved."""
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
    share = get_package_share_directory("rb3_control")
    fake = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "fake.launch.py")))
    return launch.LaunchDescription([fake, launch_testing.actions.ReadyToTest()])


class TestFake(TrajectoryChecks, unittest.TestCase):
    final_tol = 1e-3
    hold_tol = 1e-4
    hold_seconds = 10
    max_tracking_error = 1e-2  # mock components track perfectly

    @classmethod
    def setUpClass(cls):
        cls.setup_node(use_sim_time=False)

    @classmethod
    def tearDownClass(cls):
        cls.teardown_node()
