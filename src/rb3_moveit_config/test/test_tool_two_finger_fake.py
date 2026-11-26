"""PLACEHOLDER tool 'two_finger' on fake hardware (rb3_gripper tool selector). No real driver involved."""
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
from tool_checks import ToolChecks  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_moveit_config")
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "demo.launch.py")),
        launch_arguments={"rviz": "false", "tool": "two_finger"}.items())
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


class TestTool(ToolChecks, unittest.TestCase):
    TOOL = "two_finger"

    @classmethod
    def setUpClass(cls):
        cls.setup_node()

    @classmethod
    def tearDownClass(cls):
        cls.teardown_node()
