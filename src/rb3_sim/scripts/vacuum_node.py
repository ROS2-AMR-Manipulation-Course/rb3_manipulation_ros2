#!/usr/bin/env python3
"""PLACEHOLDER vacuum suction for the placeholder vacuum tool (rb3_gripper tool:=vacuum). SIMULATION ONLY.

Works for any world: the pickable boxes are `suction_objects`; their sizes (`object.<name>.size`) and the Gazebo/MoveIt
height offset (`world_z_offset`, non-zero when the robot stands on a pedestal) come from a parameter yaml
(config/pick_place_suction.yaml or config/warehouse_scene.yaml).

Service  /vacuum/set_suction (std_srvs/SetBool):
  data=true  : if a known object has a face within `attach_distance` of the cup-face centre (vacuum_tcp) and that
               face looks at the cups (within `max_tilt_deg`), attach it (Gazebo DetachableJoint) and succeed.
               Otherwise fail with a message (suction stays off, nothing moves).
  data=false : release the attached object (detach); succeeds also when nothing is attached.
Topics: /vacuum/suction (std_msgs/Bool) and /vacuum/attached (std_msgs/String, '' when nothing), latched.
Objects are boxes whose poses come from Gazebo (/world/<name>/pose/info, read with
gz-transport because ros_gz_bridge drops the entity names). Attach/detach are gz Empty messages for the
DetachableJoint plugins in the sim URDF. The DetachableJoint plugin creates its joint at start-up (object attached to link6), so this node first
detaches every object (repeatedly until Gazebo reports it detached) and only then accepts suction requests.
Never touches a real robot: it only talks to Gazebo.
"""
import math
import threading

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from gz.msgs10.boolean_pb2 import Boolean as GzBoolean
from gz.msgs10.empty_pb2 import Empty as GzEmpty
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener


def rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class VacuumNode(Node):

    def __init__(self):
        super().__init__('vacuum_node', allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)
        def declare(name, default):  # parameters from the launch file / yaml are already declared
            if not self.has_parameter(name):
                self.declare_parameter(name, default)
        declare('suction_objects', 'cube_red,cube_blue,cube_yellow')
        declare('world_z_offset', 0.0)
        declare('attach_distance', 0.015)
        declare('max_tilt_deg', 15.0)
        declare('world_frame', 'world')
        declare('tcp_frame', 'vacuum_tcp')
        declare('pose_topic', '/world/rb3_pick_place/pose/info')
        self.objects = [o for o in self.get_parameter('suction_objects').value.split(',') if o]
        self.size = {}
        for o in self.objects:
            if not self.has_parameter(f'object.{o}.size'):
                raise RuntimeError(f'object.{o}.size missing: pass a suction_config yaml that lists it')
            self.size[o] = [float(v) for v in self.get_parameter(f'object.{o}.size').value]
        self.z_off = float(self.get_parameter('world_z_offset').value)
        self.dist = float(self.get_parameter('attach_distance').value)
        self.tilt = math.radians(float(self.get_parameter('max_tilt_deg').value))
        self.world = self.get_parameter('world_frame').value
        self.tcp = self.get_parameter('tcp_frame').value

        self.poses = {}
        self.lock = threading.Lock()
        self.attached = ''
        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_on = self.create_publisher(Bool, '/vacuum/suction', latched)
        self.pub_obj = self.create_publisher(String, '/vacuum/attached', latched)
        self.gz = GzNode()
        self.pub_attach = {o: self.gz.advertise(f'/vacuum/attach/{o}', GzEmpty) for o in self.objects}
        self.pub_detach = {o: self.gz.advertise(f'/vacuum/detach/{o}', GzEmpty) for o in self.objects}
        self.detach_rounds = 0
        self.joint_attached = {}   # object -> last attached state reported by the plugin (None until reported)
        for o in self.objects:
            self.joint_attached[o] = None
            self.gz.subscribe(GzBoolean, f'/vacuum/joint_state/{o}', self.on_joint_state(o))
        self.create_timer(1.0, self.release_initial)
        if not self.gz.subscribe(Pose_V, self.get_parameter('pose_topic').value, self.on_poses):
            self.get_logger().error('cannot subscribe to the Gazebo pose topic')
        self.create_service(SetBool, '/vacuum/set_suction', self.on_set)
        self.publish_state()
        self.get_logger().info(f'vacuum placeholder (simulation only); objects: {self.objects}')

    def on_joint_state(self, name):
        def cb(msg):  # gz-transport thread
            self.joint_attached[name] = bool(msg.data)
        return cb

    @property
    def ready(self):
        # the plugin reports its state only after a change, so also accept 5 detach rounds with poses known
        done = all(v is False or (v is None and self.detach_rounds >= 5) for v in self.joint_attached.values())
        return done and len(self.poses) == len(self.objects)

    def release_initial(self):
        # keep asking (a request before the plugin exists is lost) until ready
        if self.ready:
            return
        self.detach_rounds += 1
        for o, v in self.joint_attached.items():
            if v is not False and o != self.attached:
                self.pub_detach[o].publish(GzEmpty())

    def on_poses(self, msg):  # gz-transport thread
        with self.lock:
            for p in msg.pose:
                if p.name in self.objects:
                    self.poses[p.name] = (np.array([p.position.x, p.position.y, p.position.z]),
                                          (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))

    def publish_state(self):
        self.pub_on.publish(Bool(data=bool(self.attached)))
        self.pub_obj.publish(String(data=self.attached))

    def best_contact(self):
        """(object, distance, tilt_rad) of the best face facing the cup, or None if no pose/TF yet."""
        try:
            tf = self.tfbuf.lookup_transform(self.world, self.tcp, rclpy.time.Time(), Duration(seconds=1.0))
        except Exception as e:  # tf2 raises several exception types
            self.get_logger().warn(f'no TF {self.world}->{self.tcp}: {e}')
            return None
        t = tf.transform.translation
        tcp = np.array([t.x, t.y, t.z + self.z_off])  # MoveIt/robot frame -> Gazebo world
        axis = rot((tf.transform.rotation.x, tf.transform.rotation.y,
                    tf.transform.rotation.z, tf.transform.rotation.w))[:, 2]  # cup face looks along +z of vacuum_tcp
        best = None
        with self.lock:
            poses = dict(self.poses)
        for name, (pos, q) in poses.items():
            r = rot(q)
            for k in range(3):
                for s in (1.0, -1.0):
                    n = s * r[:, k]  # outward face normal
                    tilt = math.acos(max(-1.0, min(1.0, float(np.dot(n, -axis)))))
                    d = float(np.linalg.norm(tcp - (pos + n * self.size[name][k] / 2.0)))
                    if best is None or (tilt <= self.tilt, -d) > (best[2] <= self.tilt, -best[1]):
                        best = (name, d, tilt)
        return best

    def on_set(self, req, res):
        if req.data:
            if not self.ready and not self.attached:
                res.success, res.message = False, f'not ready: objects still attached by the plugin {self.joint_attached}'
                self.get_logger().info(res.message)
                return res
            if self.attached:
                res.success, res.message = True, f'already holding {self.attached}'
                return res
            best = self.best_contact()
            if best is None:
                res.success, res.message = False, 'no object pose or no tool TF yet'
            elif best[1] > self.dist or best[2] > self.tilt:
                res.success = False
                res.message = (f'no seal: nearest face of {best[0]} is {best[1] * 1000:.1f} mm away '
                               f'(limit {self.dist * 1000:.0f}), tilt {math.degrees(best[2]):.1f} deg '
                               f'(limit {math.degrees(self.tilt):.0f})')
            else:
                self.pub_attach[best[0]].publish(GzEmpty())
                self.attached = best[0]
                res.success = True
                res.message = f'attached {best[0]} ({best[1] * 1000:.1f} mm, tilt {math.degrees(best[2]):.1f} deg)'
        else:
            if self.attached:
                self.pub_detach[self.attached].publish(GzEmpty())
                res.message = f'released {self.attached}'
                self.attached = ''
            else:
                res.message = 'nothing held'
            res.success = True
        self.get_logger().info(res.message)
        self.publish_state()
        return res


def main():
    rclpy.init()
    node = VacuumNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
