"""Headless test: the simulated D435i publishes color, aligned depth, camera_info and a point cloud. Simulation only."""
import os
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

TOPICS = {"/camera/color/image_raw": Image, "/camera/aligned_depth_to_color/image_raw": Image,
          "/camera/color/camera_info": CameraInfo, "/camera/depth/color/points": PointCloud2}


@pytest.mark.launch_test
def generate_test_description():
    path = os.path.join(get_package_share_directory("rb3_vision"), "launch", "camera_sim.launch.py")
    return launch.LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                 launch_arguments={"headless": "true", "rviz": "false"}.items()),
        launch_testing.actions.ReadyToTest()])


class TestCamera(unittest.TestCase):
    def test_topics_publish(self):
        rclpy.init()
        node = rclpy.create_node("camera_test")
        got = {}
        for t, ty in TOPICS.items():
            node.create_subscription(ty, t, lambda m, t=t: got.setdefault(t, m), 1)
        end = time.time() + 90
        while time.time() < end and len(got) < len(TOPICS):
            rclpy.spin_once(node, timeout_sec=0.5)
        node.destroy_node()
        rclpy.shutdown()
        self.assertEqual(set(got), set(TOPICS), f"missing: {set(TOPICS) - set(got)}")
        self.assertEqual((got["/camera/color/image_raw"].width, got["/camera/color/image_raw"].height), (848, 480))
