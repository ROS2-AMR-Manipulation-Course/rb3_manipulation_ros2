#!/usr/bin/env python3
"""Puts cartons on the start of the conveyor in rb3_conveyor.sdf and removes them at the end. SIMULATION ONLY.

Every `interval` s (while fewer than `max_packages` exist) one carton (random one of three sizes/colours, small
random yaw) is created at the belt start through Gazebo's /world/<name>/create service. Cartons that passed the
belt end (x > `remove_x`) or fell (z < `min_z`) are removed. Talks to Gazebo only (gz-transport), never to a robot.
"""
import math
import random
import threading

import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.node import Node

# name, size (x, y, z) m, mass kg, colour
VARIANTS = [
    ('red', (0.20, 0.12, 0.08), 0.40, (0.8, 0.15, 0.15, 1)),
    ('green', (0.16, 0.10, 0.06), 0.30, (0.2, 0.65, 0.25, 1)),
    ('blue', (0.22, 0.14, 0.10), 0.50, (0.2, 0.3, 0.8, 1)),
]


def carton_sdf(name, size, mass, colour):
    sx, sy, sz = size
    ixx = mass / 12.0 * (sy * sy + sz * sz)
    iyy = mass / 12.0 * (sx * sx + sz * sz)
    izz = mass / 12.0 * (sx * sx + sy * sy)
    c = ' '.join(str(v) for v in colour)
    return f'''<sdf version="1.9"><model name="{name}"><link name="link">
<inertial><mass>{mass}</mass><inertia><ixx>{ixx:.6g}</ixx><iyy>{iyy:.6g}</iyy><izz>{izz:.6g}</izz>
<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual>
</link></model></sdf>'''


class PackageSpawner(Node):

    def __init__(self):
        super().__init__('package_spawner')
        self.declare_parameter('world_name', 'rb3_conveyor')
        self.declare_parameter('interval', 6.0)
        self.declare_parameter('max_packages', 5)
        self.declare_parameter('start_x', -0.70)
        self.declare_parameter('belt_y', 0.50)
        self.declare_parameter('belt_top', 0.40)
        self.declare_parameter('remove_x', 0.95)
        self.declare_parameter('min_z', 0.15)
        self.declare_parameter('seed', 1)
        self.world = self.get_parameter('world_name').value
        self.rng = random.Random(int(self.get_parameter('seed').value))
        self.count = 0
        self.removed = set()
        self.poses = {}
        self.lock = threading.Lock()
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{self.world}/pose/info', self.on_poses)
        self.create_timer(float(self.get_parameter('interval').value), self.spawn)
        self.create_timer(1.0, self.cleanup)
        self.get_logger().info(f'carton spawner (simulation only) for world {self.world}')

    def on_poses(self, msg):  # gz-transport thread
        with self.lock:
            for p in msg.pose:
                if p.name.startswith('pkg_') and p.name not in self.removed:
                    self.poses[p.name] = (p.position.x, p.position.y, p.position.z)

    def spawn(self):
        with self.lock:
            alive = len(self.poses)
        if alive >= int(self.get_parameter('max_packages').value):
            return
        colour, size, mass, rgba = self.rng.choice(VARIANTS)
        name = f'pkg_{self.count}_{colour}'
        self.count += 1
        req = EntityFactory()
        req.sdf = carton_sdf(name, size, mass, rgba)
        req.name = name
        req.pose.position.x = float(self.get_parameter('start_x').value)
        req.pose.position.y = float(self.get_parameter('belt_y').value)
        req.pose.position.z = float(self.get_parameter('belt_top').value) + size[2] / 2.0 + 0.005
        yaw = math.radians(self.rng.uniform(-8.0, 8.0))
        req.pose.orientation.z = math.sin(yaw / 2.0)
        req.pose.orientation.w = math.cos(yaw / 2.0)
        ok, rep = self.gz.request(f'/world/{self.world}/create', req, EntityFactory, Boolean, 3000)
        if ok and rep.data:
            self.get_logger().info(f'spawned {name}')
        else:
            self.get_logger().warn(f'could not spawn {name}')

    def cleanup(self):
        with self.lock:
            snapshot = dict(self.poses)
        for name, (x, _, z) in snapshot.items():
            if x > float(self.get_parameter('remove_x').value) or z < float(self.get_parameter('min_z').value):
                req = Entity()
                req.name = name
                req.type = Entity.MODEL
                ok, rep = self.gz.request(f'/world/{self.world}/remove', req, Entity, Boolean, 3000)
                if ok and rep.data:
                    with self.lock:
                        self.removed.add(name)
                        self.poses.pop(name, None)
                    self.get_logger().info(f'removed {name}')


def main():
    rclpy.init()
    node = PackageSpawner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
