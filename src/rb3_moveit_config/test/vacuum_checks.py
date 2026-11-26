"""Vacuum suction checks (PLACEHOLDER vacuum tool + Gazebo DetachableJoint). Simulation only; never touches a real robot."""
import math

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from pose_goals import PoseGoalMixin

CUBE = 0.05


class VacuumBase(PoseGoalMixin):
    @classmethod
    def setup_node(cls):
        super().setup_node()
        cls.suction = cls.node.create_client(SetBool, "/vacuum/set_suction")
        cls.cubes = {}
        cls.gz = GzNode()   # cube poses straight from Gazebo (ros_gz_bridge drops the entity names)
        cls.gz.subscribe(Pose_V, "/world/rb3_pick_place/pose/info", cls._on_poses)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.held = None
        cls.node.create_subscription(String, "/vacuum/attached", cls._on_held, latched)
        cls.on = None
        cls.node.create_subscription(Bool, "/vacuum/suction", cls._on_on, latched)

    @classmethod
    def _on_poses(cls, msg):
        for p in msg.pose:
            if p.name.startswith("cube_"):
                cls.cubes[p.name] = (p.position.x, p.position.y, p.position.z)

    @classmethod
    def _on_held(cls, msg):
        cls.held = msg.data

    @classmethod
    def _on_on(cls, msg):
        cls.on = msg.data

    def wait_vacuum(self):
        self.wait_ready()
        self.assertTrue(self.suction.wait_for_service(timeout_sec=60.0), "/vacuum/set_suction missing")
        self.assertTrue(self.spin_until(lambda: "cube_blue" in self.cubes and self.held is not None, 30.0),
                        "no cube poses / vacuum state")

    def add_table(self):
        self.add_box("table_top", (0.8, 1.0, 0.04), (0.6, 0.0, 0.38))

    def set_suction(self, on):
        req = SetBool.Request()
        req.data = bool(on)
        res = self.call(self.suction, req)
        self.spin_until(lambda: False, 0.3)
        print(f"suction {'on' if on else 'off'}: success={res.success} '{res.message}'")
        return res

    def cube_dist(self, name, xyz):
        return math.dist(self.cubes[name], xyz)
