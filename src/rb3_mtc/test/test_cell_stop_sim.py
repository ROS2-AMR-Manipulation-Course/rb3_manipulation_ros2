"""The cell's SOFTWARE stop (rb3_sim cell_stop.py) in Gazebo: belt moving, arm moving to a box, carrying it and leaving
it, a goal sent straight to the arm controller, and a lost stop signal. It measures how long the arm and belt take to
stand still. SIMULATION ONLY. This is not a test of an emergency stop: the software stop is not one."""
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest

os.environ.setdefault("GZ_PARTITION", f"rb3_cellstop_test_{os.getpid()}")

import launch_testing.actions  # noqa: E402,F401
import pytest  # noqa: E402
from action_msgs.msg import GoalStatus  # noqa: E402
from control_msgs.action import FollowJointTrajectory  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402
from trajectory_msgs.msg import JointTrajectoryPoint  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "rb3_vision", "test"))
import test_pick_zone_sim as zone_test  # noqa: E402
import test_vacuum_vision_plan as plan_test  # noqa: E402

JOINTS = ["base", "shoulder", "elbow", "wrist1", "wrist2", "wrist3"]
ARM_STILL_LIMIT, BELT_LIMIT, BELT_TRAVEL_LIMIT = 1.0, 0.5, 0.03      # real s, real s, m
LOST_LIMIT = 1.8                                                      # real s: 1 s timeout + belt timer + delivery


@pytest.mark.launch_test
def generate_test_description():
    return plan_test.generate_test_description()


class TestCellStop(plan_test.TestVacuumVisionPlan):
    """Uses the helpers of the plan test; its tests (and the stopper's) are removed below."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.stop = cls.node.create_client(Trigger, "/cell/stop")
        cls.reset = cls.node.create_client(Trigger, "/cell/reset")
        cls.belt = cls.node.create_client(SetBool, "/conveyor/set_running")
        cls.suction = cls.node.create_client(SetBool, "/vacuum/set_suction")
        cls.arm_action = ActionClient(cls.node, FollowJointTrajectory,
                                      "/joint_trajectory_controller/follow_joint_trajectory")
        cls.cell, cls.joint_log, cls.belt_log = [], [], []
        cls.node.create_subscription(String, "/cell/stop_state", lambda m: cls.cell.append(m.data), 100)
        cls.node.create_subscription(JointState, "/joint_states", lambda m: cls.joint_log.append(
            (time.monotonic(), dict(zip(m.name, m.position)), max(abs(v) for v in m.velocity))), 200)
        cls.node.create_subscription(Bool, "/conveyor/running",
                                     lambda m: cls.belt_log.append((time.monotonic(), m.data)), 100)

    # ---- helpers
    def spin_real(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            zone_test.rclpy.spin_once(self.node, timeout_sec=0.02)

    def attached(self):
        return self.vacuum[-1] if self.vacuum else ""

    def ready(self):
        self.spin_until(lambda: self.sim_now() > 0 and self.states and self.joint_log and self.cell, 150, "not started")

    def press_stop(self):
        sent = time.monotonic()
        q = self.joint_log[-1][1]
        result = self.call(self.stop, Trigger.Request())
        self.assertTrue(result.success, result.message)
        return sent, q

    def arm_stop_figures(self, sent, q):
        """(real s from the stop command until the last joint speed above 0.02 rad/s, rad moved after the command)"""
        after = [(t, p, v) for t, p, v in self.joint_log if t >= sent]
        self.assertGreater(len(after), 20)
        last_moving = max((t for t, _, v in after if v > 0.02), default=sent)
        travel = max(abs(p[j] - q[j]) for _, p, _ in after for j in JOINTS)
        return last_moving - sent, travel

    def assert_nothing_moves(self, seconds):
        start = len(self.joint_log)
        belt_start = len(self.belt_log)
        held = self.attached()
        self.spin_real(seconds)
        samples = [p for _, p, _ in self.joint_log[start:]]
        self.assertLess(max(abs(p[j] - samples[0][j]) for p in samples for j in JOINTS), 0.01, "the arm moved")
        self.assertFalse(any(v for _, v in self.belt_log[belt_start:]), "the belt ran")
        self.assertEqual(self.attached(), held, "suction changed")

    def send_goal(self, positions, seconds):
        self.assertTrue(self.arm_action.wait_for_server(timeout_sec=30))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        point = JointTrajectoryPoint(positions=[float(v) for v in positions])
        point.time_from_start.sec = seconds
        goal.trajectory.points = [point]
        future = self.arm_action.send_goal_async(goal)
        zone_test.rclpy.spin_until_future_complete(self.node, future, timeout_sec=20)
        return future.result()

    def finish(self, handle, seconds=60):
        future = handle.get_result_async()
        zone_test.rclpy.spin_until_future_complete(self.node, future, timeout_sec=seconds)
        self.assertIsNotNone(future.result(), "the goal did not end")
        return future.result().status

    def recover(self):
        """SIMULATION ONLY: what an operator does after a stop. Shows that the cell works again after a reset."""
        self.assertTrue(self.call(self.reset, Trigger.Request()).success)
        self.assert_nothing_moves(4.0)                              # a reset restarts nothing
        if self.attached():
            self.assertTrue(self.call(self.suction, SetBool.Request(data=False)).success)
        self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
        self.park_all()
        self.assertEqual(self.finish(self.send_goal([0.0] * 6, 8)), GoalStatus.STATUS_SUCCEEDED)
        self.spin_real(1.0)

    def pick_and_stop(self, when):
        """Runs an executing camera pick, presses stop when `when(memory)` is true. Returns (output, sent, joints)."""
        pressed = None
        memory = {}
        with tempfile.NamedTemporaryFile("w+", suffix=".log") as log:
            process = subprocess.Popen(
                ["ros2", "launch", "rb3_mtc", "vacuum_mtc.launch.py", "task:=pick_from_vision", "use_sim_time:=true",
                 "execute:=true"], stdout=log, stderr=subprocess.STDOUT, text=True, start_new_session=True)
            deadline = time.time() + 300
            try:
                while process.poll() is None:
                    self.assertLess(time.time(), deadline, "the pick did not end")
                    zone_test.rclpy.spin_once(self.node, timeout_sec=0.01)
                    if pressed is None and when(memory):
                        pressed = self.press_stop()
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGKILL)
            log.seek(0)
            out = log.read()
        self.assertIsNotNone(pressed, "the moment to press stop never came:\n" + out[-4000:])
        self.spin_real(2.0)
        return (out, *pressed)

    def check_stopped_pick(self, out, sent, q, label):
        self.assertIn("CELL_STOP", out, out[-4000:])
        self.assertIn("VISION_PICK_FAILED rc=7", out, out[-4000:])
        seconds, travel = self.arm_stop_figures(sent, q)
        print(f"CELLSTOP {label}: arm still {seconds * 1000:.0f} ms after the command, largest joint travel "
              f"{travel:.3f} rad")
        self.assertLess(seconds, ARM_STILL_LIMIT)
        self.assert_nothing_moves(6.0)                              # nothing follows: no next motion, no suction change
        self.assertTrue(self.states[-1].startswith("fault: software stop"), self.states[-3:])
        self.assertFalse(self.call(self.resume, Trigger.Request()).success)

    # ---- tests
    def test_01_stop_while_idle(self):
        self.ready()
        self.spin_sim(8.0)
        self.assertEqual(self.cell[-1], "ok")
        self.press_stop()
        self.spin_real(0.5)
        self.assertTrue(self.cell[-1].startswith("stopped"))
        refused = self.call(self.belt, SetBool.Request(data=True))
        self.assertFalse(refused.success)
        self.assertIn("software stop", refused.message)
        self.assertFalse(self.call(self.enable, SetBool.Request(data=True)).success)
        for task in (["task:=pick_place", "target_object:=pkg_l1"], ["task:=pick_from_vision"]):
            r = subprocess.run(["ros2", "launch", "rb3_mtc", "vacuum_mtc.launch.py", *task, "use_sim_time:=true",
                                "execute:=true"], capture_output=True, text=True, timeout=200)
            out = r.stdout + r.stderr
            self.assertIn("CELL_STOP nothing started: stopped", out, out[-3000:])
            self.assertNotIn("RESULT task=", out)
            self.assertNotIn("SUCTION", out)
        self.assert_nothing_moves(3.0)
        self.assertTrue(self.call(self.reset, Trigger.Request()).success)
        self.assert_nothing_moves(3.0)
        print("CELLSTOP idle: belt, stopper and pick program refused while stopped; reset started nothing")

    def test_02_stop_with_the_belt_moving(self):
        self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
        self.park_all()
        self.put("pkg_s1", -0.60, 0.70, 0)
        self.spin_sim(1.0)
        x0 = self.truth("pkg_s1")[0]
        self.assertTrue(self.call(self.enable, SetBool.Request(data=True)).success)
        self.spin_until(lambda: self.truth("pkg_s1")[0] > x0 + 0.10, 60, "the belt does not move the box")
        at_stop = self.truth("pkg_s1")[0]
        sent, _ = self.press_stop()
        self.spin_sim(3.0)
        reported = next(t for t, running in self.belt_log if t >= sent and not running) - sent
        travel = self.truth("pkg_s1")[0] - at_stop
        rest = self.truth("pkg_s1")[0]
        self.spin_sim(2.0)
        print(f"CELLSTOP belt: reported stopped {reported * 1000:.0f} ms after the command, box travelled on "
              f"{travel * 1000:.0f} mm")
        self.assertLess(reported, BELT_LIMIT)
        self.assertLess(travel, BELT_TRAVEL_LIMIT)
        self.assertLess(abs(self.truth("pkg_s1")[0] - rest), 0.003, "the box still moves")
        self.assertTrue(self.states[-1].startswith("fault: software stop"), self.states[-3:])
        self.assertFalse(self.call(self.belt, SetBool.Request(data=True)).success)
        self.assertTrue(self.call(self.reset, Trigger.Request()).success)
        self.assert_nothing_moves(3.0)
        self.assertTrue(self.states[-1].startswith("fault"), "reset must not clear the stopper's fault")

    def test_03_stop_while_moving_to_the_box(self):
        self.hold("pkg_s1", 0.70, 0, -0.45)
        box = self.truth("pkg_s1")[:3]
        home = self.arm()
        out, sent, q = self.pick_and_stop(
            lambda m: self.joint_log[-1][2] > 0.1 and max(abs(self.joint_log[-1][1][j] - home[j]) for j in JOINTS) > 0.2)
        self.assertNotIn("SUCTION on", out)
        self.assertNotIn("SUCTION off", out)
        self.check_stopped_pick(out, sent, q, "moving to the box")
        self.assertLess(max(abs(a - b) for a, b in zip(self.truth("pkg_s1")[:3], box)), 0.02, "the box was disturbed")
        self.recover()

    def test_04_stop_while_carrying_the_box(self):
        self.hold("pkg_s1", 0.70, 0, -0.45)

        def carrying(memory):
            if not self.attached():
                return False
            memory.setdefault("start", self.joint_log[-1][1])
            return (self.joint_log[-1][2] > 0.1
                    and max(abs(self.joint_log[-1][1][j] - memory["start"][j]) for j in JOINTS) > 0.5)

        out, sent, q = self.pick_and_stop(carrying)
        self.assertIn("SUCTION on", out)
        self.assertNotIn("SUCTION off", out)
        self.assertEqual(self.attached(), "pkg_s1", "the box was released")
        height = self.truth("pkg_s1")[2]
        self.check_stopped_pick(out, sent, q, "carrying the box")
        self.assertEqual(self.attached(), "pkg_s1")
        self.assertGreater(height - zone_test.BASE_Z, 0.65, "the box should still be above the belt")
        self.assertLess(abs(self.truth("pkg_s1")[2] - height), 0.01, "the held box fell or moved")
        print(f"CELLSTOP carrying: box still held, centre {height - zone_test.BASE_Z:.3f} m (belt surface 0.550)")
        self.recover()

    def test_05_stop_while_leaving_the_released_box(self):
        self.hold("pkg_s1", 0.70, 0, -0.45)

        def leaving(memory):
            if self.attached():
                memory["held"] = True
                return False
            return memory.get("held", False) and self.joint_log[-1][2] > 0.08

        out, sent, q = self.pick_and_stop(leaving)
        self.assertIn("SUCTION off", out)
        self.check_stopped_pick(out, sent, q, "leaving the released box")
        self.recover()

    def test_06_a_goal_sent_straight_to_the_arm_while_stopped_is_cancelled(self):
        self.press_stop()
        start = len(self.joint_log)
        q = self.joint_log[-1][1]
        handle = self.send_goal([0.8, 0.0, 0.0, 0.0, 0.0, 0.0], 8)
        status = self.finish(handle, 30) if handle.accepted else None
        self.spin_real(2.0)
        travel = max(abs(p[j] - q[j]) for _, p, _ in self.joint_log[start:] for j in JOINTS)
        print(f"CELLSTOP direct arm goal while stopped: status {status}, joint travel before the cancel {travel:.3f} rad")
        self.assertIn(status, (None, GoalStatus.STATUS_CANCELED))
        self.assertLess(travel, 0.1)
        self.assert_nothing_moves(3.0)
        self.assertTrue(self.call(self.reset, Trigger.Request()).success)
        self.assertEqual(self.finish(self.send_goal([0.0] * 6, 6)), GoalStatus.STATUS_SUCCEEDED)

    def test_07_a_lost_stop_signal_counts_as_a_stop(self):
        """Kills the cell_stop process of THIS simulation (same partition and domain), with the belt running."""
        mine = []
        for pid in os.listdir("/proc"):
            if not pid.isdigit():
                continue
            try:
                with open(f"/proc/{pid}/cmdline", "rb") as f:
                    command = f.read().decode(errors="replace").split("\0")
                with open(f"/proc/{pid}/environ", "rb") as f:
                    env = f.read().decode(errors="replace").split("\0")
            except OSError:
                continue
            if (any(c.endswith("rb3_sim/cell_stop.py") for c in command)
                    and f"GZ_PARTITION={os.environ['GZ_PARTITION']}" in env
                    and f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '')}" in
                    (env if os.environ.get("ROS_DOMAIN_ID") else env + ["ROS_DOMAIN_ID="])):
                mine.append(int(pid))
        self.assertEqual(len(mine), 1, mine)
        self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
        self.park_all()
        self.assertTrue(self.call(self.belt, SetBool.Request(data=True)).success)
        self.spin_real(1.5)
        self.assertTrue(self.belt_log[-1][1])
        killed = time.monotonic()
        os.kill(mine[0], signal.SIGKILL)
        self.spin_real(3.0)
        reported = next(t for t, running in self.belt_log if t >= killed and not running) - killed
        print(f"CELLSTOP signal lost: belt reported stopped {reported * 1000:.0f} ms after cell_stop was killed")
        self.assertLess(reported, LOST_LIMIT)
        refused = self.call(self.belt, SetBool.Request(data=True))
        self.assertFalse(refused.success)
        self.assertIn("no signal", refused.message)
        r = subprocess.run(["ros2", "launch", "rb3_mtc", "vacuum_mtc.launch.py", "task:=pick_place",
                            "target_object:=pkg_l1", "use_sim_time:=true", "execute:=true"],
                           capture_output=True, text=True, timeout=200)
        self.assertIn("CELL_STOP nothing started: no signal", r.stdout + r.stderr)
        self.assert_nothing_moves(3.0)


for _inherited in [n for n in dir(plan_test.TestVacuumVisionPlan) if n.startswith("test_")]:
    if _inherited not in TestCellStop.__dict__:
        setattr(TestCellStop, _inherited, None)
del _inherited
