#!/usr/bin/env python3
"""Starts and stops the roller conveyor in the simulation. SIMULATION ONLY: it only publishes the roller speed on the
Gazebo topic; it does not talk to any robot or real conveyor.

  ros2 service call /conveyor/set_running std_srvs/srv/SetBool "{data: true}"      # start
  ros2 service call /conveyor/set_running std_srvs/srv/SetBool "{data: false}"     # stop
Publishes /conveyor/running (std_msgs/Bool). The belt is stopped when the node starts.
With require_cell_stop (set by the launch file) the belt runs only while cell_stop.py says "ok" on /cell/stop_state: a
stop, or no signal for cell_stop_timeout real seconds, stops it and refuses a start. This is a SOFTWARE stop, not an
emergency stop; and if this node dies, the simulated rollers keep their last speed.
"""
import time

import rclpy
from gz.msgs10.double_pb2 import Double
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from std_msgs.msg import Bool, String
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
        self.require_stop = bool(self.declare_parameter('require_cell_stop', False).value)
        self.stop_timeout = float(self.declare_parameter('cell_stop_timeout', 1.0).value)
        self.cell_state, self.cell_time = None, None
        self.create_subscription(String, '/cell/stop_state', self.on_cell_state, 10)
        self.create_timer(0.2, self.publish)  # repeated, so a late-started simulation also gets the command
        self.get_logger().info(f'conveyor control (simulation only), speed {self.speed} m/s, '
                               f'{"running" if self.running else "stopped"}')

    def blocked(self):
        """Why the belt may not run now, or '' if it may."""
        if self.cell_state is not None and self.cell_state != 'ok':
            return self.cell_state
        if self.require_stop and (self.cell_time is None or time.monotonic() - self.cell_time > self.stop_timeout):
            return 'no signal from the software stop (cell_stop)'
        return ''

    def on_cell_state(self, msg):
        self.cell_state, self.cell_time = msg.data, time.monotonic()
        if self.running and self.blocked():
            self.publish()

    def publish(self):
        if self.running and self.blocked():
            self.running = False
            self.get_logger().warn(f'belt stopped: {self.blocked()}')
        self.command.publish(Double(data=self.speed / self.radius if self.running else 0.0))
        self.state.publish(Bool(data=self.running))

    def set_running(self, request, response):
        if request.data and self.blocked():
            response.success, response.message = False, f'belt not started: {self.blocked()}'
            self.get_logger().warn(response.message)
            return response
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
