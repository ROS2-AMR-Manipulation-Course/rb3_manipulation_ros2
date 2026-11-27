#!/usr/bin/env python3
"""SOFTWARE stop for the simulated warehouse cell. SIMULATION ONLY.

IT IS NOT AN EMERGENCY STOP AND NOT A SAFETY FUNCTION. It is ordinary software: it can be slow, hang, crash or lose its
messages. A real robot or conveyor needs a physical, safety-rated emergency stop that works without any of this, and this
node must never be used to replace, bypass or change it.

  ros2 service call /cell/stop std_srvs/srv/Trigger     # stop the belt and the arm; stays stopped
  ros2 service call /cell/reset std_srvs/srv/Trigger    # allow commands again; restarts NOTHING

/cell/stop_state (std_msgs/String), sent 10 times a second and at once on a change: "ok" or "stopped: ...". The belt node
and the vacuum pick program treat a missing signal like a stop.
On stop: the state is sent FIRST (so that programs know before their motion fails), then the belt is told to stop, MoveIt
is told to stop executing and every goal of the arm controller is cancelled. While stopped, any new arm goal that is
seen is cancelled as well. Suction is not touched: a held box is not dropped on purpose.
"""
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


class CellStop(Node):

    def __init__(self):
        super().__init__('cell_stop')
        action = self.declare_parameter('arm_action', '/joint_trajectory_controller/follow_joint_trajectory').value
        self.state = 'ok'
        self.state_pub = self.create_publisher(String, '/cell/stop_state', 10)
        self.moveit_stop = self.create_publisher(String, '/trajectory_execution_event', 10)
        self.belt = self.create_client(SetBool, '/conveyor/set_running')
        self.cancel = self.create_client(CancelGoal, action + '/_action/cancel_goal')
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, action + '/_action/status', self.on_status, status_qos)
        self.create_service(Trigger, '/cell/stop', self.on_stop)
        self.create_service(Trigger, '/cell/reset', self.on_reset)
        # a steady clock: the signal must go on although simulation time can stand still or jump
        self.create_timer(0.1, self.publish, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @property
    def stopped(self):
        return self.state != 'ok'

    def publish(self):
        self.state_pub.publish(String(data=self.state))

    def cancel_arm(self):
        if self.cancel.service_is_ready():
            self.cancel.call_async(CancelGoal.Request())   # zero id and zero time: every goal of the controller
            return True
        return False

    def on_status(self, msg):
        active = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
        if self.stopped and any(s.status in active for s in msg.status_list):
            self.get_logger().warn('arm goal while stopped: cancelling it')
            self.cancel_arm()

    def on_stop(self, _request, response):
        self.state = 'stopped: software stop requested (reset needed)'
        self.publish()
        missing = []
        if self.belt.service_is_ready():
            self.belt.call_async(SetBool.Request(data=False))
        else:
            missing.append('conveyor service')
        self.moveit_stop.publish(String(data='stop'))
        if not self.cancel_arm():
            missing.append('arm controller')
        response.success = not missing
        response.message = ('stop sent to belt and arm; check in the simulation that both stand still' if not missing
                            else 'STOPPED STATE SET, but could not reach: ' + ', '.join(missing))
        self.get_logger().warn(f'SOFTWARE STOP: {response.message}')
        return response

    def on_reset(self, _request, response):
        was = self.stopped
        self.state = 'ok'
        self.publish()
        response.success = True
        response.message = ('reset: commands are allowed again; nothing was restarted' if was else 'was not stopped')
        self.get_logger().info(response.message)
        return response


def main():
    rclpy.init()
    node = None
    try:
        node = CellStop()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
