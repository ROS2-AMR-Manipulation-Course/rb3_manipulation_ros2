"""Stage 5 kinematics/planning checks (fake hardware and Gazebo). Simulation only; never a real robot."""
import math
import random

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (AttachedCollisionObject, BoundingVolume, CollisionObject, Constraints,
                             OrientationConstraint, PlanningScene, PositionConstraint)
from moveit_msgs.srv import GetCartesianPath, GetPositionFK, GetStateValidity
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

from moveit_checks import JOINTS, SUCCESS, MoveItBase

TIP = "gripper_tcp"
FRAME = "link0"                      # MoveIt planning frame (world -> link0 is identity)
Q1 = [0.4, 0.5, 1.0, -0.6, 0.5, 0.3]  # bent, away from the straight-arm singularity; reachable by construction
LIMIT = 3.14


def dur(traj):
    p = traj.joint_trajectory.points[-1].time_from_start
    return p.sec + p.nanosec * 1e-9


class PlanningBase(MoveItBase):
    @classmethod
    def setup_node(cls):
        super().setup_node()
        cls.cart = cls.node.create_client(GetCartesianPath, "/compute_cartesian_path")
        cls.tfbuf = Buffer()
        cls.tfl = TransformListener(cls.tfbuf, cls.node)

    def wait_planning(self):
        self.wait_ready()
        self.assertTrue(self.cart.wait_for_service(timeout_sec=60.0))

    # ---- helpers
    def fk_pose(self, q, link=TIP):
        req = GetPositionFK.Request()
        req.header.frame_id = FRAME
        req.fk_link_names = [link]
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = [float(x) for x in q]
        res = self.call(self.fk, req)
        self.assertEqual(res.error_code.val, SUCCESS)
        return res.pose_stamped[0].pose

    @staticmethod
    def dist(a, b):
        return math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))

    @staticmethod
    def offset(pose, dx=0.0, dy=0.0, dz=0.0):
        p = Pose()
        p.position.x, p.position.y, p.position.z = pose.position.x + dx, pose.position.y + dy, pose.position.z + dz
        p.orientation = pose.orientation
        return p

    def pose_goal(self, pose, pos_tol=1e-3, rot_tol=1e-2):
        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = FRAME
        pc.link_name = TIP
        pc.constraint_region = BoundingVolume(primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol])],
                                              primitive_poses=[pose])
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = FRAME
        oc.link_name = TIP
        oc.orientation = pose.orientation
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = rot_tol
        oc.weight = 1.0
        c.position_constraints = [pc]
        c.orientation_constraints = [oc]
        return c

    def cartesian(self, waypoints, start_q=None, collisions=True):
        req = GetCartesianPath.Request()
        req.header.frame_id = FRAME
        req.start_state.joint_state.name = JOINTS
        req.start_state.joint_state.position = [float(x) for x in (start_q or self.current())]
        req.group_name = "arm"
        req.link_name = TIP
        req.waypoints = waypoints
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = collisions
        res = self.call(self.cart, req, timeout=60.0)
        return res.fraction, res.solution

    def is_valid(self, q, attached=()):
        req = GetStateValidity.Request()
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = [float(x) for x in q]
        req.robot_state.attached_collision_objects = list(attached)   # the service ignores the scene's own attached objects
        return self.call(self.valid, req).valid

    def scene_diff(self, objects=(), attached=()):
        from moveit_msgs.srv import ApplyPlanningScene
        req = ApplyPlanningScene.Request()
        req.scene = PlanningScene(is_diff=True)
        req.scene.world.collision_objects = list(objects)
        req.scene.robot_state.is_diff = True
        req.scene.robot_state.attached_collision_objects = list(attached)
        self.assertTrue(self.call(self.scene, req).success)

    @staticmethod
    def box(name, center, size, op=CollisionObject.ADD):
        o = CollisionObject()
        o.header.frame_id = FRAME
        o.id = name
        o.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
        p = Pose()
        p.position.x, p.position.y, p.position.z = center
        p.orientation.w = 1.0
        o.primitive_poses = [p]
        o.operation = op
        return o

    def go_to(self, q, scale=None):
        res = self.plan(q, execute=True, timeout=120.0, scale=scale)
        self.assertEqual(res.error_code.val, SUCCESS, f"execute to {q} failed")
        self.spin_until(lambda: False, 1.0)
        return res


class PlanningChecks(PlanningBase):
    """Planning tests that need only move_group + a controller (run on fake hardware)."""

    # ---- 5b IK (the full 300-pose KDL vs pick_ik comparison is scripts/benchmark_ik.py)
    def test_p00_ik_roundtrip(self):
        from moveit_msgs.srv import GetPositionIK
        self.wait_planning()
        ik = self.node.create_client(GetPositionIK, "/compute_ik")
        self.assertTrue(ik.wait_for_service(timeout_sec=30.0))
        rng = random.Random(7)
        ok = 0
        n = 60
        for _ in range(n):
            q = [rng.uniform(-3.0, 3.0) for _ in range(6)]
            target = self.fk_pose(q)
            req = GetPositionIK.Request()
            req.ik_request.group_name = "arm"
            req.ik_request.ik_link_name = TIP
            req.ik_request.pose_stamped.header.frame_id = FRAME
            req.ik_request.pose_stamped.pose = target
            req.ik_request.avoid_collisions = False
            req.ik_request.timeout.nanosec = int(0.1e9)
            req.ik_request.robot_state.joint_state.name = JOINTS
            req.ik_request.robot_state.joint_state.position = [rng.uniform(-3.0, 3.0) for _ in range(6)]
            res = self.call(ik, req)
            if res.error_code.val == SUCCESS:
                sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
                got = self.fk_pose([sol[j] for j in JOINTS])
                ok += self.dist(got.position, target.position) < 1e-3
        print(f"IK round trip (random seeds, {n} poses): {ok}/{n} within 1 mm")
        self.assertGreaterEqual(ok / n, 0.95)

    # ---- 5a FK
    def test_p01_fk_analytic_base_rotation(self):
        self.wait_planning()
        ref = self.fk_pose([0.0] * 6)
        r0 = math.hypot(ref.position.x, ref.position.y)
        worst = 0.0
        for a in (0.5, 1.0, math.pi / 2, math.pi, -2.0):
            p = self.fk_pose([a, 0, 0, 0, 0, 0])
            worst = max(worst, abs(math.hypot(p.position.x, p.position.y) - r0), abs(p.position.z - ref.position.z))
        p = self.fk_pose([math.pi, 0, 0, 0, 0, 0])
        print(f"FK: base rotation keeps radius/height (max dev {worst:.2e} m); base=pi -> y {p.position.y:+.4f} (zero pose {ref.position.y:+.4f})")
        self.assertLess(worst, 1e-6)
        self.assertAlmostEqual(p.position.y, -ref.position.y, delta=1e-6)

    def test_p02_fk_consistent_with_tf(self):
        self.wait_planning()
        self.go_to(Q1)
        self.assertTrue(self.spin_until(lambda: self.tfbuf.can_transform(FRAME, TIP, rclpy.time.Time()), 10.0))
        tf = self.tfbuf.lookup_transform(FRAME, TIP, rclpy.time.Time()).transform.translation
        fk = self.fk_pose(self.current()).position
        err = self.dist(tf, fk)
        print(f"FK vs TF at Q1: {err:.2e} m; tcp = ({fk.x:.4f}, {fk.y:.4f}, {fk.z:.4f})")
        self.assertLess(err, 2e-3)  # joint states and TF are sampled at slightly different times
        self.go_to([0.0] * 6)

    # ---- 5c planning
    def test_p03_ompl_pose_goal_repeatability(self):
        self.wait_planning()
        target = self.fk_pose(Q1)
        ok = 0
        durs = []
        for i in range(5):
            res = self.plan(None, constraints=self.pose_goal(target))
            if res.error_code.val == SUCCESS:
                ok += 1
                pts = res.planned_trajectory.joint_trajectory.points
                names = res.planned_trajectory.joint_trajectory.joint_names
                end = [pts[-1].positions[names.index(j)] for j in JOINTS]
                self.assertLess(self.dist(self.fk_pose(end).position, target.position), 3e-3)
                durs.append(dur(res.planned_trajectory))
        print(f"OMPL pose goal: {ok}/5 plans succeeded, durations {[round(d, 2) for d in durs]} s")
        self.assertGreaterEqual(ok, 4)

    def test_p04_pilz_ptp_and_lin(self):
        self.wait_planning()
        self.go_to(Q1)
        start = self.fk_pose(self.current())
        goal = self.offset(start, dz=0.05)
        res = self.plan(None, pipeline="pilz_industrial_motion_planner", planner="LIN",
                        constraints=self.pose_goal(goal))
        print(f"Pilz LIN +5 cm z: error code {res.error_code.val}")
        self.assertEqual(res.error_code.val, SUCCESS)
        pts = res.planned_trajectory.joint_trajectory.points
        names = res.planned_trajectory.joint_trajectory.joint_names
        # straightness: sampled tip positions against the chord start->goal
        worst = 0.0
        for k in range(0, len(pts), max(1, len(pts) // 12)):
            q = [pts[k].positions[names.index(j)] for j in JOINTS]
            p = self.fk_pose(q).position
            s = (p.z - start.position.z) / 0.05
            on = (start.position.x, start.position.y, start.position.z + 0.05 * s)
            worst = max(worst, math.dist((p.x, p.y, p.z), on))
        print(f"Pilz LIN: {len(pts)} points, max deviation from the straight line {worst * 1e3:.2f} mm")
        self.assertLess(worst, 2e-3)
        res = self.plan(None, pipeline="pilz_industrial_motion_planner", planner="PTP",
                        constraints=self.pose_goal(goal))
        print(f"Pilz PTP pose goal: error code {res.error_code.val}")
        self.assertEqual(res.error_code.val, SUCCESS)
        self.go_to([0.0] * 6)

    def test_p05_cartesian_line_and_square(self):
        self.wait_planning()
        q0 = Q1
        s = self.fk_pose(q0)
        frac, traj = self.cartesian([self.offset(s, dz=0.08)], start_q=q0)
        print(f"computeCartesianPath +8 cm z: fraction {frac:.3f}, {len(traj.joint_trajectory.points)} points")
        self.assertGreaterEqual(frac, 0.95)
        square = [self.offset(s, dx=0.06), self.offset(s, dx=0.06, dy=0.06),
                  self.offset(s, dy=0.06), self.offset(s)]
        frac, traj = self.cartesian(square, start_q=q0)
        print(f"computeCartesianPath 6 cm square (horizontal): fraction {frac:.3f}, {len(traj.joint_trajectory.points)} points")
        self.assertGreaterEqual(frac, 0.95)

    # ---- 5d collision
    def test_p06_plan_around_box_and_blocked_cartesian(self):
        self.wait_planning()
        q0 = Q1
        s = self.fk_pose(q0)
        mid = (s.position.x, s.position.y, s.position.z + 0.04)
        free, _ = self.cartesian([self.offset(s, dz=0.08)], start_q=q0)
        self.scene_diff([self.box("blocker", mid, (0.2, 0.2, 0.02))])
        try:
            blocked, _ = self.cartesian([self.offset(s, dz=0.08)], start_q=q0)
            print(f"Cartesian path through a box: fraction {blocked:.3f} (free: {free:.3f})")
            self.assertLess(blocked, 0.6)
        finally:
            self.scene_diff([self.box("blocker", mid, (0.2, 0.2, 0.02), CollisionObject.REMOVE)])

    def test_p07_ompl_avoids_box_on_straight_path(self):
        self.wait_planning()
        start, goal = [0.0, 0.3, 0.0, 0.0, 0.0, 0.0], [1.0, 0.3, 0.0, 0.0, 0.0, 0.0]
        self.go_to(start)
        mid_q = [0.5, 0.3, 0.0, 0.0, 0.0, 0.0]
        mid = self.fk_pose(mid_q).position
        wall = self.box("wall", (mid.x, mid.y, mid.z), (0.06, 0.06, 0.06))
        self.scene_diff([wall])
        try:
            self.assertFalse(self.is_valid(mid_q), "box does not block the straight joint-space path")
            res = self.plan(goal)
            print(f"OMPL joint goal around a box that blocks the straight path: error code {res.error_code.val}")
            self.assertEqual(res.error_code.val, SUCCESS)
            pts = res.planned_trajectory.joint_trajectory.points
            names = res.planned_trajectory.joint_trajectory.joint_names
            bad = sum(1 for p in pts if not self.is_valid([p.positions[names.index(j)] for j in JOINTS]))
            print(f"  {len(pts)} trajectory points, {bad} in collision")
            self.assertEqual(bad, 0)
        finally:
            wall.operation = CollisionObject.REMOVE
            self.scene_diff([wall])
        self.go_to([0.0] * 6)

    def test_p08_attached_object_collides(self):
        self.wait_planning()
        home = [0.0] * 6
        tcp = self.fk_pose(home).position
        side = self.box("side_box", (tcp.x + 0.04, tcp.y, tcp.z), (0.04, 0.04, 0.04))
        cube = AttachedCollisionObject()
        cube.link_name = TIP
        cube.object = self.box("held_cube", (tcp.x, tcp.y, tcp.z), (0.05, 0.05, 0.05))
        cube.touch_links = ["gripper_base", "gripper_left_finger", "gripper_right_finger", TIP]
        self.scene_diff([side])
        try:
            v_without = self.is_valid(home)
            v_with = self.is_valid(home, [cube])
            print(f"side box vs gripper: valid without cube {v_without}, with attached cube {v_with}")
            self.assertTrue(v_without)
            self.assertFalse(v_with)
        finally:
            self.scene_diff([self.box("side_box", (tcp.x + 0.04, tcp.y, tcp.z), (0.04, 0.04, 0.04), CollisionObject.REMOVE)])

    # ---- 5f limits and singularities
    def test_p09_limits_and_unreachable_fail_safely(self):
        self.wait_planning()
        res = self.plan([LIMIT - 0.01, 0, 0, 0, 0, 0], timeout=60.0)
        print(f"goal at joint limit (3.13): error code {res.error_code.val}")
        self.assertEqual(res.error_code.val, SUCCESS)
        res = self.plan([LIMIT + 0.2, 0, 0, 0, 0, 0], timeout=60.0)
        peak = 0.0
        if res.error_code.val == SUCCESS:
            peak = max(abs(v) for p in res.planned_trajectory.joint_trajectory.points for v in p.positions)
        print(f"goal beyond joint limit (3.34): error code {res.error_code.val}, peak |position| in the plan {peak:.4f} rad")
        self.assertLessEqual(peak, LIMIT + 1e-6)   # whatever MoveIt answers, the plan must never leave the limits
        far = Pose()
        far.position.x, far.position.y, far.position.z = 0.0, -0.3, 3.0
        far.orientation.w = 1.0
        res = self.plan(None, constraints=self.pose_goal(far), timeout=60.0)
        print(f"pose goal 3 m up (unreachable): error code {res.error_code.val}")
        self.assertNotEqual(res.error_code.val, SUCCESS)

    def test_p10_near_singularity(self):
        self.wait_planning()
        home_pose = self.fk_pose([0.0] * 6)
        frac, _ = self.cartesian([self.offset(home_pose, dz=0.5)], start_q=[0.0] * 6)
        print(f"Cartesian path straight up 0.5 m from the (fully stretched) home pose: fraction {frac:.3f}")
        self.assertLess(frac, 0.95)   # beyond reach: must stop early, not crash or invent a path
        rng = random.Random(3)
        ok = 0
        for _ in range(20):
            q = [rng.uniform(-0.05, 0.05) for _ in range(6)]       # clustered around the singular home pose
            ok += self.plan(None, constraints=self.pose_goal(self.fk_pose(q), pos_tol=2e-3), timeout=30.0).error_code.val == SUCCESS
        print(f"pose goals within +-0.05 rad of the singular home pose: {ok}/20 planned")
        self.assertGreaterEqual(ok, 15)


class ExecutionChecks(PlanningBase):
    """Execution tracking and duration vs scaling (fake hardware and Gazebo)."""

    exec_tol = 3e-2

    def _timed_execute(self, q, scale):
        import time
        planned = dur(self.plan(q, scale=scale).planned_trajectory)
        t0 = time.time()
        res = self.plan(q, execute=True, scale=scale, timeout=180.0)
        wall = time.time() - t0
        self.assertEqual(res.error_code.val, SUCCESS)
        self.spin_until(lambda: False, 1.0)
        err = max(abs(a - b) for a, b in zip(self.current(), q))
        return planned, wall, err

    def test_e01_execution_vs_scaling(self):
        self.wait_planning()
        rows = []
        for scale in (0.1, 0.3):
            planned, wall, err = self._timed_execute(Q1, scale)
            rows.append((scale, planned, wall, err))
            print(f"execute scale {scale}: planned {planned:.2f} s, wall incl. planning {wall:.2f} s, final error {err:.2e} rad")
            self.assertLess(err, self.exec_tol)
            self.assertGreater(wall, 0.9 * planned)
            self.assertLess(wall, 1.6 * planned + 4.0)
            self._timed_execute([0.0] * 6, scale)
        self.assertLess(rows[1][1], rows[0][1])   # faster at higher scaling
