"""Headless end-to-end test: sim + simulated D435i + detector sees ArUco ids 0,1,2 on the cube tops. Simulation only."""
import os
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from std_msgs.msg import Int32MultiArray

# (x, y) of the cubes in the world / link0 (spawn_z = 0); top face z = 0.40 + 0.05 = 0.45
CUBES = {0: (0.45, -0.2), 1: (0.45, 0.0), 2: (0.45, 0.2)}


@pytest.mark.launch_test
def generate_test_description():
    path = os.path.join(get_package_share_directory("rb3_aruco"), "launch", "aruco_sim.launch.py")
    return launch.LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                 launch_arguments={"headless": "true", "rviz": "false"}.items()),
        launch_testing.actions.ReadyToTest()])


class TestAruco(unittest.TestCase):
    def test_detects_cube_markers(self):
        rclpy.init()
        node = rclpy.create_node("aruco_test")
        last = {}
        node.create_subscription(PoseArray, "/aruco/markers", lambda m: last.update(poses=m), 5)
        node.create_subscription(Int32MultiArray, "/aruco/ids", lambda m: last.update(ids=list(m.data)), 5)
        end = time.time() + 90
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.5)
            if sorted(last.get("ids", [])) == [0, 1, 2] and len(last["poses"].poses) == 3:
                break
        node.destroy_node()
        rclpy.shutdown()
        self.assertEqual(sorted(last.get("ids", [])), [0, 1, 2], f"ids seen: {last.get('ids')}")
        for mid, pose in zip(last["ids"], last["poses"].poses):
            ex, ey = CUBES[mid]
            self.assertAlmostEqual(pose.position.x, ex, delta=0.03, msg=f"id {mid} x")
            self.assertAlmostEqual(pose.position.y, ey, delta=0.03, msg=f"id {mid} y")
            self.assertAlmostEqual(pose.position.z, 0.45, delta=0.03, msg=f"id {mid} z")
