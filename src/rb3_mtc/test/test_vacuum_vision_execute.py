"""V5b: picks EXECUTED in Gazebo from camera measurements. 10 picks in a row: the belt brings a box into the zone, the
vacuum arm picks it using only camera data and delivers it to the bin of its size; the belt stays still meanwhile.
Then: a pick interrupted by disabling the stopper, and a pick whose suction fails. Gazebo's truth only places the boxes
and checks the result. SIMULATION ONLY (private Gazebo partition); never run against a robot."""
import math
import os
import re
import subprocess
import sys
import tempfile
import time
import unittest

os.environ.setdefault("GZ_PARTITION", f"rb3_visionpick_test_{os.getpid()}")

import launch
import launch_testing.actions
import pytest
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from std_srvs.srv import SetBool, Trigger

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "rb3_vision", "test"))
import test_pick_zone_sim as zone_test  # noqa: E402
import test_vacuum_vision_plan as plan_test  # noqa: E402
from test_box_detector_sim import BOXES, SIZES  # noqa: E402

# A second box on the belt in some runs; it must not be disturbed. {run: (box, x at the start)}. 0.07 m: already past
# the stop position (the stopper ignores it), rides on to about 0.5 to 0.6 m. -0.62 m: follows the picked box.
NEIGHBOUR = {2: ("pkg_s1", 0.07), 3: ("pkg_s1", 0.07), 7: ("pkg_s2", -0.62)}


@pytest.mark.launch_test
def generate_test_description():
    return plan_test.generate_test_description()


def command(*args):
    return ["ros2", "launch", "rb3_mtc", "vacuum_mtc.launch.py", "task:=pick_from_vision", "use_sim_time:=true",
            "execute:=true", *args]


class TestVacuumVisionExecute(plan_test.TestVacuumVisionPlan):
    """Uses the helpers of the plan test; its tests (and the stopper's) are removed below."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        with open(os.path.join(get_package_share_directory("rb3_sim"), "config", "warehouse_scene.yaml")) as f:
            scene = plan_test.yaml.safe_load(f)["/**"]["ros__parameters"]
        cls.bins = {kind: scene["zone"][zone] for kind, zone in scene["zone_of_kind"].items()}

    def pick(self, during=None, args=()):
        """Runs one executing pick; `during(moved)` is called while it runs. Returns (output, belt reports seen)."""
        start = len(self.belt_states)
        home = self.arm()
        with tempfile.NamedTemporaryFile("w+", suffix=".log") as log:
            process = subprocess.Popen(command(*args), stdout=log, stderr=subprocess.STDOUT, text=True)
            deadline = time.time() + 420
            try:
                while process.poll() is None:
                    self.assertLess(time.time(), deadline, "the pick did not finish")
                    zone_test.rclpy.spin_once(self.node, timeout_sec=0.05)
                    if during and self.joints:
                        now = dict(zip(self.joints[-1].name, self.joints[-1].position))
                        if max(abs(now[j] - home[j]) for j in home) > 0.2:
                            during()
                            during = None
            finally:
                if process.poll() is None:
                    process.kill()
            log.seek(0)
            out = log.read()
        self.assertIsNone(during, "the arm never moved:\n" + out[-4000:])
        self.spin_sim(2.0)
        return out, self.belt_states[start:]

    def in_bin(self, name):
        """The box rests completely inside the bin of its size (Gazebo truth). Returns its offset from the bin centre."""
        x, y, z, yaw = self.truth(name)
        size, zone = SIZES[BOXES[name]], self.bins[BOXES[name]]
        a = math.radians(yaw)
        hx = zone_test.half_x(size, yaw)
        hy = abs(size[0] / 2 * math.sin(a)) + abs(size[1] / 2 * math.cos(a))
        dx, dy = x - zone["position"][0], y - zone["position"][1]
        where = f"{name} at ({x:.3f}, {y:.3f}, {z - zone_test.BASE_Z:.3f}), bin {zone['name']}"
        self.assertLessEqual(abs(dx) + hx, zone["inner"][0] / 2 + 0.005, where)
        self.assertLessEqual(abs(dy) + hy, zone["inner"][1] / 2 + 0.005, where)
        self.assertAlmostEqual(z - zone_test.BASE_Z, zone["floor_z"] + size[2] / 2, delta=0.02, msg=where)
        return dx, dy

    def send_home(self):
        """SIMULATION ONLY: joint move back to the upright start pose after a test left the arm at a box."""
        goal = ("{trajectory: {joint_names: [base, shoulder, elbow, wrist1, wrist2, wrist3], points: "
                "[{positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 6}}]}}")
        subprocess.run(["ros2", "action", "send_goal", "/joint_trajectory_controller/follow_joint_trajectory",
                        "control_msgs/action/FollowJointTrajectory", goal], capture_output=True, timeout=90, check=True)
        self.spin_until(lambda: max(abs(v) for v in self.arm().values()) < 0.05, 60, "arm not home")

    def test_06_ten_picks_in_a_row(self):
        self.spin_until(lambda: self.sim_now() > 0 and self.states and self.joints, 150, "not started")
        self.spin_sim(8.0)                                  # the suction node releases its start-up joints first
        for run, (name, y, yaw, start) in enumerate(zone_test.RUNS, 1):
            extra = [(NEIGHBOUR[run][0], NEIGHBOUR[run][1], 0.70, 0)] if run in NEIGHBOUR else []
            self.hold(name, y, yaw, start, extra=extra)
            neighbour = self.truth(extra[0][0])[:3] if extra else None
            refused = []

            def try_continue():
                result = self.call(self.resume, Trigger.Request())
                refused.append((result.success, result.message))

            began = time.time()
            out, belt = self.pick(during=try_continue if run == 1 else None)
            tail = "\n".join(l for l in out.splitlines() if re.search(r"VISION|RESULT|EXECUTION|SUCTION|FAIL|ERROR", l))
            self.assertIn("VISION_PICK_DONE", out, f"run {run}:\n{tail[-5000:]}")
            self.assertIn("VISION_SPEED velocity_scale=0.15 acceleration_scale=0.15", out)
            self.assertEqual(re.findall(r"EXECUTION task=(\w+) error_code=(-?\d+)", out),
                             [("grasp", "1"), ("carry", "1"), ("release", "1")], tail)
            self.assertRegex(out, r"SUCTION on success=(1|true)")
            self.assertRegex(out, r"SUCTION off success=(1|true)")
            self.assertNotIn(True, belt, f"run {run}: the belt moved during the pick")
            self.assertEqual(self.states[-1], "holding")
            dx, dy = self.in_bin(name)
            self.assertLess(max(abs(v) for v in self.arm().values()), 0.05, "arm not back home")
            if run == 1:
                self.assertEqual(refused[0][0], False)
                self.assertIn("pick is in progress", refused[0][1])
                print("V5b continue during a pick: refused")
            if neighbour:
                moved = math.dist(self.truth(extra[0][0])[:3], neighbour)
                self.assertLess(moved, 0.005, f"run {run}: the neighbour on the belt moved")
            if run == len(zone_test.RUNS):                   # after a finished pick the belt may run on
                self.assertTrue(self.call(self.resume, Trigger.Request()).success)
                self.spin_until(lambda: self.belt_states[-1] is True, 20, "belt did not run on")
            print(f"V5b pick {run:2d}/10 {name} yaw {yaw:4d} y {y:.2f}: delivered to bin "
                  f"{self.bins[BOXES[name]]['name']}, offset ({dx * 1000:+.0f}, {dy * 1000:+.0f}) mm; belt still"
                  f"{'; neighbour untouched' if neighbour else ''}; {time.time() - began:.0f} s")
        print("V5b 10/10 picks delivered in a row")

    def test_07_leaving_holding_during_a_pick_stops_the_next_steps(self):
        self.hold("pkg_s1", 0.70, 0, -0.45)
        before = self.truth("pkg_s1")[:3]

        def disable():
            self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)

        out, belt = self.pick(during=disable)
        self.assertIn("VISION_ABORT", out, out[-4000:])
        self.assertIn("VISION_PICK_FAILED", out)
        self.assertNotIn("SUCTION on", out)
        self.assertNotIn("EXECUTION task=carry", out)
        self.assertNotIn(True, belt)
        self.assertLess(math.dist(self.truth("pkg_s1")[:3], before), 0.02, "the box was disturbed")
        print("V5b stopper disabled during the first motion: that motion finished, suction stayed off, nothing more moved")
        self.park_all()
        self.send_home()

    def test_08_suction_failure_keeps_the_belt_locked(self):
        self.hold("pkg_s1", 0.70, 0, -0.45)
        out, belt = self.pick(args=("overrides:=" + self.bad_suction(),))
        self.assertIn("service /vacuum/no_such_service not available", out, out[-4000:])
        self.assertIn("VISION_PICK_FAILED rc=5", out)
        self.assertNotIn("VISION_PICK_DONE", out)
        self.assertNotIn(True, belt)
        refused = self.call(self.resume, Trigger.Request())
        self.assertFalse(refused.success)
        self.assertIn("pick is in progress", refused.message)
        self.assertEqual(self.states[-1], "holding")
        self.assertTrue(self.call(self.enable, SetBool.Request(data=False)).success)
        self.spin_until(lambda: self.states[-1] == "idle", 10, "disable did not clear the lock")
        print("V5b suction failure: pick failed, belt stayed locked and stopped until disable")

    @staticmethod
    def bad_suction():
        f = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
        f.write('"/**":\n  ros__parameters:\n    suction_service: /vacuum/no_such_service\n')
        f.close()
        return f.name


for _inherited in [n for n in dir(plan_test.TestVacuumVisionPlan) if n.startswith("test_")]:
    if _inherited not in TestVacuumVisionExecute.__dict__:
        setattr(TestVacuumVisionExecute, _inherited, None)
del _inherited
