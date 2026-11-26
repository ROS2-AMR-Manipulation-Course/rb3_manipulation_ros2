"""Shared MoveIt checks for fake hardware and Gazebo. Simulation/fake only: never talks to a real robot."""
import re
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetPositionFK, GetStateValidity
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

JOINTS = ["base", "shoulder", "elbow", "wrist1", "wrist2", "wrist3"]
HOME = [0.0] * 6
GOAL_A = [0.0, 0.3, 0.0, 0.2, 0.0, 0.0]
SCALE = 0.1          # velocity/acceleration scaling used in the tests
MAX_VEL = 3.14       # joint_limits.yaml (unverified)
MAX_ACC = 2.0        # joint_limits.yaml (PLACEHOLDER)
SUCCESS = 1


class MoveItBase:
    """Node, clients and helpers (no tests). Subclass defines exec_tol and calls setup_node() / teardown_node()."""

    @classmethod
    def setup_node(cls):
        rclpy.init()
        cls.node = rclpy.create_node("rb3_moveit_test")
        cls.pos = {}
        cls.node.create_subscription(JointState, "/joint_states", cls._on_js, 10)
        cls.move = ActionClient(cls.node, MoveGroup, "/move_action")
        cls.fk = cls.node.create_client(GetPositionFK, "/compute_fk")
        cls.valid = cls.node.create_client(GetStateValidity, "/check_state_validity")
        cls.scene = cls.node.create_client(ApplyPlanningScene, "/apply_planning_scene")

    @classmethod
    def teardown_node(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_js(cls, msg):
        cls.pos.update(zip(msg.name, msg.position))

    def spin_until(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if cond():
                return True
        return False

    def call(self, client, request, timeout=30.0):
        fut = client.call_async(request)
        self.assertTrue(self.spin_until(fut.done, timeout), "service call timed out")
        return fut.result()

    def wait_ready(self):
        self.assertTrue(self.move.wait_for_server(timeout_sec=120.0), "move_action missing")
        for c in (self.fk, self.valid, self.scene):
            self.assertTrue(c.wait_for_service(timeout_sec=60.0))
        self.assertTrue(self.spin_until(lambda: all(j in self.pos for j in JOINTS), 60.0), "no joint states")
        # wait until the follow_joint_trajectory action is up, via a successful no-op later; settle
        self.spin_until(lambda: False, 2.0)

    def current(self):
        return [self.pos[j] for j in JOINTS]

    def joint_goal(self, q, joints=None):
        c = Constraints()
        for n, v in zip(joints or JOINTS, q):
            jc = JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-3,
                                 tolerance_below=1e-3, weight=1.0)
            c.joint_constraints.append(jc)
        return c

    def plan(self, q, pipeline="ompl", planner="", execute=False, timeout=90.0, group="arm", joints=None, scale=None, constraints=None):
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = group
        r.pipeline_id = pipeline
        r.planner_id = planner
        r.num_planning_attempts = 3
        r.allowed_planning_time = 10.0
        r.max_velocity_scaling_factor = scale or SCALE
        r.max_acceleration_scaling_factor = scale or SCALE
        r.start_state.is_diff = True
        r.goal_constraints = [constraints if constraints is not None else self.joint_goal(q, joints)]
        goal.planning_options.plan_only = not execute
        fut = self.move.send_goal_async(goal)
        self.assertTrue(self.spin_until(fut.done, 20.0))
        handle = fut.result()
        self.assertTrue(handle.accepted, "move_action goal rejected")
        rf = handle.get_result_async()
        self.assertTrue(self.spin_until(rf.done, timeout), "no move_action result")
        return rf.result().result

    def tcp_position(self, q):
        req = GetPositionFK.Request()
        req.header.frame_id = "world"
        req.fk_link_names = ["tcp"]
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = [float(x) for x in q]
        res = self.call(self.fk, req)
        self.assertEqual(res.error_code.val, SUCCESS)
        p = res.pose_stamped[0].pose.position
        return p.x, p.y, p.z


class MoveItChecks(MoveItBase):
    """Arm planning tests (Stage 4)."""

    def test_01_forward_kinematics_zero_pose(self):
        self.wait_ready()
        x, y, z = self.tcp_position(HOME)
        print(f"FK tcp at zero pose: ({x:.4f}, {y:.4f}, {z:.4f})")
        for got, want in zip((x, y, z), (0.0, -0.2074, 1.3692)):
            self.assertAlmostEqual(got, want, delta=1e-3)

    def test_02_srdf_and_zero_pose_valid(self):
        self.wait_ready()
        srdf = open(get_package_share_directory("rb3_moveit_config") + "/config/rb3.srdf").read()
        self.assertIn('<group name="arm">', srdf)
        self.assertIn('group_state name="home"', srdf)
        n_disabled = len(re.findall(r"<disable_collisions\s+link1", srdf))
        print(f"disabled collision pairs in SRDF: {n_disabled}")
        self.assertEqual(n_disabled, 20)  # arm + placeholder-gripper pairs (docs/moveit_config.md)
        req = GetStateValidity.Request()
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = HOME
        self.assertTrue(self.call(self.valid, req).valid, "zero pose reported in collision")

    def test_03_ompl_plan_and_time_parameterization(self):
        self.wait_ready()
        res = self.plan(GOAL_A)
        self.assertEqual(res.error_code.val, SUCCESS)
        pts = res.planned_trajectory.joint_trajectory.points
        self.assertGreater(len(pts), 2)
        names = res.planned_trajectory.joint_trajectory.joint_names
        last = [pts[-1].positions[names.index(j)] for j in JOINTS]
        self.assertLess(max(abs(a - b) for a, b in zip(last, GOAL_A)), 2e-3)
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in pts]
        self.assertTrue(all(b >= a for a, b in zip(times, times[1:])))
        vmax = max(abs(v) for p in pts for v in p.velocities)
        print(f"OMPL plan: {len(pts)} points, duration {times[-1]:.2f}s, max joint velocity {vmax:.3f} rad/s")
        self.assertLessEqual(vmax, MAX_VEL * SCALE + 1e-3)

    def test_04_pilz_ptp_plan(self):
        self.wait_ready()
        res = self.plan(GOAL_A, pipeline="pilz_industrial_motion_planner", planner="PTP")
        print(f"Pilz PTP error code: {res.error_code.val}")
        self.assertEqual(res.error_code.val, SUCCESS)
        self.assertGreater(len(res.planned_trajectory.joint_trajectory.points), 1)

    def test_05_collision_with_obstacle_fails_then_recovers(self):
        self.wait_ready()
        x, y, z = self.tcp_position(GOAL_A)
        box = CollisionObject()
        box.header.frame_id = "world"
        box.id = "test_box"
        prim = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.3, 0.3, 0.3])
        box.primitives = [prim]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.w = 1.0
        box.primitive_poses = [pose]
        box.operation = CollisionObject.ADD
        req = ApplyPlanningScene.Request()
        req.scene = PlanningScene(is_diff=True)
        req.scene.world.collision_objects = [box]
        self.assertTrue(self.call(self.scene, req).success)
        res = self.plan(GOAL_A, timeout=60.0)
        print(f"plan to a goal inside an obstacle: error code {res.error_code.val}")
        self.assertNotEqual(res.error_code.val, SUCCESS)
        box.operation = CollisionObject.REMOVE
        req.scene.world.collision_objects = [box]
        self.assertTrue(self.call(self.scene, req).success)
        self.assertEqual(self.plan(GOAL_A).error_code.val, SUCCESS)

    def test_06_plan_and_execute_through_controller(self):
        self.wait_ready()
        res = self.plan(GOAL_A, execute=True, timeout=120.0)
        self.assertEqual(res.error_code.val, SUCCESS, "execute to GOAL_A failed")
        self.spin_until(lambda: False, 1.0)
        err = max(abs(a - b) for a, b in zip(self.current(), GOAL_A))
        print(f"after execute: max joint error {err:.2e} rad")
        self.assertLess(err, self.exec_tol)
        res = self.plan(HOME, execute=True, timeout=120.0)
        self.assertEqual(res.error_code.val, SUCCESS, "execute back to home failed")
        self.spin_until(lambda: False, 1.0)
        err = max(abs(a) for a in self.current())
        print(f"after return home: max joint error {err:.2e} rad")
        self.assertLess(err, self.exec_tol)
