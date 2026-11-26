#!/usr/bin/env python3
"""Starts and stops the roller conveyor in the simulation. SIMULATION ONLY: it only publishes the roller speed on the
Gazebo topic; it does not talk to any robot or real conveyor.

  ros2 service call /conveyor/set_running std_srvs/srv/SetBool "{data: true}"      # start
  ros2 service call /conveyor/set_running std_srvs/srv/SetBool "{data: false}"     # stop
Publishes /conveyor/running (std_msgs/Bool). The belt is stopped when the node starts.
"""
import rclpy
from gz.msgs10.double_pb2 import Double
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


class Conveyor(Node):

    def __init__(self):
        super().__init__('conveyor')
        self.speed = float(self.declare_parameter('speed', 0.15).value)                  # m/s at the roller surface
        self.radius = float(self.declare_parameter('roller_radius', 0.02).value)         # m
        self.running = bool(self.declare_parameter('running', False).value)
        if not 0.0 < self.speed <= 0.5:
            raise ValueError(f'speed must be in (0, 0.5] m/s, got {self.speed}')
        self.gz = GzNode()
        self.command = self.gz.advertise(self.declare_parameter('gz_topic', '/conveyor/cmd_vel').value, Double)
        self.state = self.create_publisher(Bool, '/conveyor/running', 10)
        self.create_service(SetBool, '/conveyor/set_running', self.set_running)
        self.create_timer(0.2, self.publish)  # repeated, so a late-started simulation also gets the command
        self.get_logger().info(f'conveyor control (simulation only), speed {self.speed} m/s, '
                               f'{"running" if self.running else "stopped"}')

    def publish(self):
        self.command.publish(Double(data=self.speed / self.radius if self.running else 0.0))
        self.state.publish(Bool(data=self.running))

    def set_running(self, request, response):
        self.running = bool(request.data)
        self.publish()
        response.success = True
        response.message = f'belt running at {self.speed} m/s' if self.running else 'belt stopped'
        self.get_logger().info(response.message)
        return response


def main():
    rclpy.init()
    node = None
    try:
        node = Conveyor()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():  # a real error; otherwise Ctrl+C invalidated the context while publishing
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
