#!/usr/bin/env python3
"""Stops the conveyor when a tracked box is in the pick zone and publishes its measurement once it is still.
It also stops the belt (state "fault") when an unrecognised object comes into the pick zone.
SIMULATION ONLY. It commands the conveyor service only, never a robot, and is NOT a safety function: if this node dies,
nothing stops the belt.

  ros2 service call /pick_zone/set_enabled std_srvs/srv/SetBool "{data: true}"   # start the belt and watch for boxes
  ros2 service call /pick_zone/continue std_srvs/srv/Trigger                     # after a held box: run on
  ros2 service call /pick_zone/set_enabled std_srvs/srv/SetBool "{data: false}"  # stop the belt (also clears a fault)
After the cell's software stop (/cell/stop_state, see rb3_sim cell_stop.py; also when its signal goes missing after it
was received) the stopper goes to "fault" and refuses enable and continue until the stop is reset.

/pick_zone/set_pick_active (std_srvs/SetBool) is used by the picking program: true locks the held belt (continue is
refused), false after a successful pick releases it. After a failed pick only disable removes the lock.

Publishes (latched): /pick_zone/state (std_msgs/String: "idle", "running", "stopping", "holding", "fault: reason") and
/pick_zone/box (rb3_vision_msgs/TrackedBox: the measurement of the box now being held).
"""
import math
import time
from types import SimpleNamespace

import rclpy
from rb3_vision.zone_stopper import StopperSettings, ZoneStopper
from rb3_vision_msgs.msg import TrackedBox, TrackedBoxArray
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger


class PickZoneStopper(Node):

    def __init__(self):
        super().__init__('pick_zone_stopper')
        self.stopper = ZoneStopper(StopperSettings(**{
            k: type(getattr(StopperSettings, k))(self.declare_parameter(k, getattr(StopperSettings, k)).value)
            for k in StopperSettings.__dataclass_fields__}))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/pick_zone/state', latched)
        self.box_pub = self.create_publisher(TrackedBox, '/pick_zone/box', latched)
        self.belt = self.create_client(SetBool, '/conveyor/set_running')
        self.last_seen = {}          # track id -> the latest TrackedBox message
        self.cell_state, self.cell_time = None, None
        self.frame_header = None
        self.shown = None
        self.create_subscription(TrackedBoxArray, '/vision/tracked_boxes', self.on_boxes, 10)
        self.create_subscription(Bool, '/conveyor/running', self.on_belt, 10)
        self.create_subscription(String, '/cell/stop_state', self.on_cell_state, 10)
        self.create_service(SetBool, '/pick_zone/set_enabled', self.on_enable)
        self.create_service(Trigger, '/pick_zone/continue', self.on_continue)
        self.create_service(SetBool, '/pick_zone/set_pick_active', self.on_pick)
        # a steady clock: the watchdog must work although simulation time can stand still or jump
        self.create_timer(0.2, self.on_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.show()

    def on_boxes(self, msg):
        self.frame_header = msg.header
        self.last_seen = {item.track_id: item for item in msg.boxes}
        boxes = []
        for item in msg.boxes:
            c, q, s = item.detection.bbox.center.position, item.detection.bbox.center.orientation, item.detection.bbox.size
            boxes.append(SimpleNamespace(track_id=item.track_id, x=c.x, y=c.y, z=c.z, length=s.x, width=s.y, height=s.z,
                                         yaw=2 * math.atan2(q.z, q.w), vx=item.velocity.x, vy=item.velocity.y,
                                         velocity_valid=item.velocity_valid))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.act(self.stopper.frame(stamp, boxes, time.monotonic(), msg.unrecognised))

    def on_belt(self, msg):
        self.act(self.stopper.belt_report(msg.data, time.monotonic()))

    def blocked(self):
        """The software stop's reason to do nothing, or ''. Without any cell_stop (never heard) there is none."""
        if self.cell_state is None:
            return ''
        if self.cell_state != 'ok':
            return self.cell_state
        return 'no signal from the software stop (cell_stop)' if time.monotonic() - self.cell_time > 1.0 else ''

    def on_cell_state(self, msg):
        self.cell_state, self.cell_time = msg.data, time.monotonic()
        if msg.data != 'ok' and self.stopper.state not in ('idle', 'fault'):
            self.act(self.stopper.software_stop(msg.data, time.monotonic()))

    def on_tick(self):
        if self.blocked() and self.stopper.state not in ('idle', 'fault'):
            self.act(self.stopper.software_stop(self.blocked(), time.monotonic()))
        self.act(self.stopper.tick(time.monotonic()))

    def on_enable(self, request, response):
        if request.data and self.blocked():
            response.success, response.message = False, self.blocked()
            return response
        if request.data and not self.belt.service_is_ready():
            response.success, response.message = False, 'no conveyor service /conveyor/set_running'
            return response
        if request.data and self.stopper.state != 'idle':
            response.success, response.message = False, f'already {self.stopper.state}; disable first'
            return response
        self.act(self.stopper.enable(time.monotonic()) if request.data else self.stopper.disable())
        response.success, response.message = True, self.stopper.state
        return response

    def on_continue(self, _request, response):
        if self.blocked():
            response.success, response.message = False, self.blocked()
            return response
        if self.stopper.state != 'holding':
            response.success, response.message = False, f'no held box (state {self.stopper.state})'
            return response
        if self.stopper.pick_active:
            response.success, response.message = False, 'a pick is in progress (or failed: disable to clear)'
            return response
        self.act(self.stopper.resume(time.monotonic()))
        response.success, response.message = True, 'running'
        return response

    def on_pick(self, request, response):
        response.success, response.message = self.stopper.set_pick(request.data)
        self.get_logger().info(f'pick lock {"on" if request.data else "off"}: {response.message}')
        return response

    def act(self, actions):
        for kind, value in actions:
            if kind == 'belt':
                self.command_belt(value)
            else:
                self.publish_box(value)
        self.show()

    def command_belt(self, running):
        if not self.belt.service_is_ready():
            self.get_logger().error('conveyor service not available')
            self.act(self.stopper.belt_failed('service not available', time.monotonic()))
            return

        def done(future):
            if future.exception() or not future.result().success:
                self.act(self.stopper.belt_failed(str(future.exception() or future.result().message), time.monotonic()))

        self.belt.call_async(SetBool.Request(data=running)).add_done_callback(done)

    def publish_box(self, held):
        item = TrackedBox(track_id=held.track_id, velocity_valid=True, in_pick_zone=True,
                          age=self.last_seen[held.track_id].age if held.track_id in self.last_seen else 0.0)
        d = item.detection
        d.header, d.id = self.frame_header, str(held.track_id)
        if held.track_id in self.last_seen:
            d.results = self.last_seen[held.track_id].detection.results
        d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.center.position.z = held.x, held.y, held.z
        d.bbox.center.orientation.z, d.bbox.center.orientation.w = math.sin(held.yaw / 2), math.cos(held.yaw / 2)
        d.bbox.size.x, d.bbox.size.y, d.bbox.size.z = held.length, held.width, held.height
        self.box_pub.publish(item)
        self.get_logger().info(f'holding box {held.track_id}: centre ({held.x:.3f}, {held.y:.3f}, {held.z:.3f}) '
                               f'size {held.length:.3f} x {held.width:.3f} x {held.height:.3f}, '
                               f'yaw {math.degrees(held.yaw):.1f} deg')

    def show(self):
        text = f'fault: {self.stopper.reason}' if self.stopper.state == 'fault' else self.stopper.state
        if text != self.shown:
            self.shown = text
            # two separate calls: rclpy raises if one source line logs with different severities
            if self.stopper.state == 'fault':
                self.get_logger().error(f'state: {text}')
            else:
                self.get_logger().info(f'state: {text}')
            self.state_pub.publish(String(data=text))


def main():
    rclpy.init()
    node = PickZoneStopper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
