#!/usr/bin/env python3
"""Relabel the Gazebo rgbd point cloud frame. SIMULATION ONLY.

Gazebo's rgbd_camera publishes images in the optical convention but the cloud in x-forward (camera_link) axes,
while both carry the same frame_id. This relay republishes the cloud with frame_id = camera_link so TF is correct.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


class CloudFrameFix(Node):
    def __init__(self):
        super().__init__("cloud_frame_fix")
        self.declare_parameter("frame_id", "camera_link")
        self.frame = self.get_parameter("frame_id").value
        self.pub = self.create_publisher(PointCloud2, "/camera/depth/color/points", 2)  # reliable: ~10 MB/msg is dropped as best-effort UDP
        self.create_subscription(PointCloud2, "/camera/depth/color/points_gz", self.cb, 2)

    def cb(self, msg):
        msg.header.frame_id = self.frame
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(CloudFrameFix())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException, rclpy.exceptions.RCLError):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
