"""Shared FollowJointTrajectory checks, run against fake hardware and Gazebo. Simulation/fake only."""
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory as FJT
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ["base", "shoulder", "elbow", "wrist1", "wrist2", "wrist3"]
ACTION = "/joint_trajectory_controller/follow_joint_trajectory"
LIMIT = 3.14  # URDF limit (unverified against the manufacturer datasheet)


def point(t, positions):
    p = JointTrajectoryPoint()
    p.positions = [float(x) for x in positions]
    p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
    return p


class TrajectoryChecks:
    """Mixin. Subclass must define: final_tol, hold_tol, hold_seconds, max_tracking_error,
    and call setup_node() in setUpClass."""

    @classmethod
    def setup_node(cls, use_sim_time=False):
        rclpy.init()
        cls.node = rclpy.create_node("rb3_traj_test", parameter_overrides=[
            rclpy.Parameter("use_sim_time", value=use_sim_time)])
        cls.pos = {}
        cls.max_err = 0.0
        cls.samples = 0
        cls.track = False
        cls.node.create_subscription(JointState, "/joint_states", cls._on_js, 10)
        cls.node.create_subscription(JointTrajectoryControllerState,
                                     "/joint_trajectory_controller/controller_state", cls._on_state, 10)
        cls.client = ActionClient(cls.node, FJT, ACTION)

    @classmethod
    def teardown_node(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_js(cls, msg):
        cls.pos.update(zip(msg.name, msg.position))

    @classmethod
    def _on_state(cls, msg):
        if cls.track and msg.error.positions:
            cls.samples += 1
            cls.max_err = max(cls.max_err, max(abs(e) for e in msg.error.positions))

    # ---- helpers
    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def spin_until(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if cond():
                return True
        return False

    def wait_controllers_active(self):
        cli = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        self.assertTrue(cli.wait_for_service(timeout_sec=90.0), "controller_manager not up")
        end = time.time() + 90
        while time.time() < end:
            fut = cli.call_async(ListControllers.Request())
            self.spin_until(fut.done, 5.0)
            if fut.done():
                st = {c.name: c.state for c in fut.result().controller}
                if (st.get("joint_state_broadcaster") == "active"
                        and st.get("joint_trajectory_controller") == "active"):
                    break
            self.spin(1.0)
        else:
            self.fail("controllers not active")
        self.assertTrue(self.client.wait_for_server(timeout_sec=30.0), "action server missing")
        self.assertTrue(self.spin_until(lambda: len(self.pos) == 6, 20.0), "no joint states")

    def goal(self, names, points):
        g = FJT.Goal()
        g.trajectory.joint_names = list(names)
        g.trajectory.points = points
        return g

    def send(self, goal):
        fut = self.client.send_goal_async(goal)
        self.spin_until(fut.done, 10.0)
        return fut.result()

    def result_of(self, handle, timeout=40.0):
        fut = handle.get_result_async()
        self.assertTrue(self.spin_until(fut.done, timeout), "no result")
        return fut.result()

    def go(self, positions, seconds=3.0):
        h = self.send(self.goal(JOINTS, [point(seconds, positions)]))
        self.assertTrue(h.accepted)
        return self.result_of(h)

    def go_zero(self):
        cur = [self.pos[j] for j in JOINTS]
        secs = max(2.0, max(abs(c) for c in cur) * 2.0)
        self.go([0.0] * 6, secs)
        self.spin(1.0)

    def current(self):
        return [self.pos[j] for j in JOINTS]

    # ---- tests (numbered so they run in order)
    def test_01_valid_trajectory_and_tracking(self):
        self.wait_controllers_active()
        self.go_zero()
        target = [0.0, 0.3, 0.0, 0.2, 0.0, 0.0]
        cls = type(self)
        cls.track, cls.max_err, cls.samples = True, 0.0, 0
        res = self.go(target, 3.0)
        self.spin(0.5)
        cls.track = False
        self.assertEqual(res.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(res.result.error_code, FJT.Result.SUCCESSFUL)
        err = max(abs(a - b) for a, b in zip(self.current(), target))
        print(f"final joint error: {err:.2e} rad; max tracking error during move: {cls.max_err:.2e} rad")
        self.assertLess(err, self.final_tol)
        self.assertGreater(cls.samples, 5, "no controller_state samples received")
        self.assertLess(cls.max_err, self.max_tracking_error)

    def test_02_hold_at_nonzero_pose(self):
        self.wait_controllers_active()
        target = [0.0, 0.3, 0.0, 0.2, 0.0, 0.0]
        self.go(target, 3.0)
        self.spin(1.0)
        first = self.current()
        self.spin(self.hold_seconds)
        drift = max(abs(a - b) for a, b in zip(self.current(), first))
        print(f"drift at non-zero pose over {self.hold_seconds}s wall: {drift:.2e} rad")
        self.assertLess(drift, self.hold_tol)

    def test_03_rejects_malformed_goals(self):
        self.wait_controllers_active()
        cases = {
            "missing joints": self.goal(JOINTS[:2], [point(2, [0.1, 0.1])]),
            "wrong joint name": self.goal(JOINTS[:5] + ["nope"], [point(2, [0] * 6)]),
            "empty trajectory": self.goal(JOINTS, []),
            "non-monotonic times": self.goal(JOINTS, [point(2, [0] * 6), point(1, [0] * 6)]),
        }
        for label, g in cases.items():
            h = self.send(g)
            print(f"{label}: accepted={h.accepted}")
            self.assertFalse(h.accepted, label)

    def test_04_goal_beyond_joint_limit_is_not_reached(self):
        self.wait_controllers_active()
        self.go_zero()
        peak = 0.0
        h = self.send(self.goal(JOINTS, [point(14.0, [4.0, 0, 0, 0, 0, 0])]))  # slow: lag stays small
        self.assertTrue(h.accepted)
        fut = h.get_result_async()
        end = time.time() + 40
        while not fut.done() and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            peak = max(peak, abs(self.pos["base"]))
        res = fut.result()
        print(f"4.0 rad goal: peak base position {peak:.3f} rad, status {res.status}, error_code {res.result.error_code}")
        self.assertGreater(peak, LIMIT - 0.1, "joint never approached the limit (test not meaningful)")
        self.assertLess(peak, LIMIT + 0.02, "joint exceeded URDF limit")
        self.assertNotEqual(res.result.error_code, FJT.Result.SUCCESSFUL, "out-of-limit goal reported as success")
        self.go_zero()

    def test_05_nan_goal_does_not_move_robot(self):
        self.wait_controllers_active()
        self.go_zero()
        before = self.current()
        h = self.send(self.goal(JOINTS, [point(2.0, [math.nan] * 6)]))
        if h.accepted:
            res = self.result_of(h)
            print(f"NaN goal accepted, status {res.status}, error_code {res.result.error_code}")
        else:
            print("NaN goal rejected")
        self.spin(1.0)
        moved = max(abs(a - b) for a, b in zip(self.current(), before))
        self.assertLess(moved, 1e-2, "robot moved on a NaN goal")

    def test_06_preemption(self):
        self.wait_controllers_active()
        self.go_zero()
        h1 = self.send(self.goal(JOINTS, [point(8.0, [0, 0.5, 0, 0, 0, 0])]))
        self.assertTrue(h1.accepted)
        self.spin(1.0)
        h2 = self.send(self.goal(JOINTS, [point(3.0, [0] * 6)]))
        self.assertTrue(h2.accepted)
        r1 = self.result_of(h1)
        r2 = self.result_of(h2)
        print(f"preempted goal status {r1.status}; new goal status {r2.status}")
        self.assertNotEqual(r1.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(r2.status, GoalStatus.STATUS_SUCCEEDED)

    def test_07_cancel_stops_motion(self):
        self.wait_controllers_active()
        self.go_zero()
        h = self.send(self.goal(JOINTS, [point(8.0, [0, 0.5, 0, 0, 0, 0])]))
        self.assertTrue(h.accepted)
        self.spin(1.5)
        cf = h.cancel_goal_async()
        self.spin_until(cf.done, 10.0)
        r = self.result_of(h)
        self.assertEqual(r.status, GoalStatus.STATUS_CANCELED)
        self.spin(1.0)
        a = self.current()
        self.spin(2.0)
        b = self.current()
        stopped = max(abs(x - y) for x, y in zip(a, b))
        print(f"after cancel: shoulder at {a[1]:.3f} rad, movement over 2 s {stopped:.2e} rad")
        self.assertLess(stopped, 5e-3)
        self.assertLess(a[1], 0.5 - 0.05, "cancel did not interrupt the move")
        self.go_zero()
