"""Grasp, lift and release a 5 cm cube with the PLACEHOLDER gripper in Gazebo (headless). Simulation only."""
import os
import re
import subprocess
import sys
import unittest

import launch
from control_msgs.action import GripperCommand
import launch_testing.actions
import pytest
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gripper_checks import CLOSED, GripperBase  # noqa: E402
from moveit_checks import JOINTS, SUCCESS  # noqa: E402

WORLD = "rb3_empty"
CUBE = """<sdf version='1.9'><model name='grasp_cube'><link name='link'>
<inertial><mass>0.1</mass><inertia><ixx>4.17e-5</ixx><iyy>4.17e-5</iyy><izz>4.17e-5</izz></inertia></inertial>
<collision name='c'><geometry><box><size>0.05 0.05 0.05</size></box></geometry>
<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
<visual name='v'><geometry><box><size>0.05 0.05 0.05</size></box></geometry>
<material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse></material></visual>
</link></model></sdf>"""

# Two thin static posts under the cube's outer edges (x = +-0.0225): the cube starts centred between the open
# fingers (2 cm gap on each side, fingers are only +-0.01 wide in x) and is NOT resting on a finger.
POSTS = """<sdf version='1.9'><model name='grasp_posts'><static>true</static><link name='link'>
<collision name='a'><pose>0.0225 0 0.6721 0 0 0</pose><geometry><box><size>0.005 0.03 1.3442</size></box></geometry></collision>
<visual name='va'><pose>0.0225 0 0.6721 0 0 0</pose><geometry><box><size>0.005 0.03 1.3442</size></box></geometry></visual>
<collision name='b'><pose>-0.0225 0 0.6721 0 0 0</pose><geometry><box><size>0.005 0.03 1.3442</size></box></geometry></collision>
<visual name='vb'><pose>-0.0225 0 0.6721 0 0 0</pose><geometry><box><size>0.005 0.03 1.3442</size></box></geometry></visual>
</link></model></sdf>"""


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_moveit_config")
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim_moveit.launch.py")),
        launch_arguments={"rviz": "false", "headless": "true", "world": WORLD + ".sdf"}.items())
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


def cube_position():
    out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", f"/world/{WORLD}/pose/info"],
                         capture_output=True, text=True, timeout=30).stdout
    m = re.search(r'name: "grasp_cube"\s+id: \d+\s+position \{([^}]*)\}', out)
    assert m, "grasp_cube pose not found"
    vals = dict(re.findall(r"([xyz]): (-?[\d.e+-]+)", m.group(1)))
    return [float(vals.get(a, 0.0)) for a in "xyz"]


class TestGrasp(GripperBase, unittest.TestCase):
    exec_tol = 3e-2

    @classmethod
    def setUpClass(cls):
        cls.setup_node()

    @classmethod
    def tearDownClass(cls):
        cls.teardown_node()

    def test_grasp_lift_release(self):
        self.wait_gripper()
        self.grip(0.0)
        tcp0 = self.fk_link("gripper_tcp", [0.0] * 6)
        for name, sdf, z in (("grasp_posts", POSTS, 0.0), ("grasp_cube", CUBE, tcp0[2] + 0.0005)):
            subprocess.run(["ros2", "run", "ros_gz_sim", "create", "-world", WORLD, "-name", name,
                            "-string", sdf, "-x", str(tcp0[0]), "-y", str(tcp0[1]), "-z", str(z)],
                           check=True, capture_output=True, timeout=60)
        self.spin_until(lambda: False, 2.0)
        c = cube_position()
        print(f"cube at rest between open fingers: {c}")
        goal = GripperCommand.Goal()
        goal.command.position = CLOSED
        goal.command.max_effort = 10.0
        gf = self.gcmd.send_goal_async(goal)
        for _ in range(8):
            self.spin_until(lambda: False, 0.25)
            print(f"  t: left={self.pos['gripper_left_finger_joint']:.4f} right={self.pos['gripper_right_finger_joint']:.4f} cube_z={cube_position()[2]:.4f}")
        self.spin_until(gf.done, 10.0)
        rf = gf.result().get_result_async()
        self.spin_until(rf.done, 30.0)
        r = rf.result().result
        print(f"close on cube: left={self.pos['gripper_left_finger_joint']:.4f} stalled={r.stalled} reached={r.reached_goal}")
        # fingers must stop on the cube (inner gap 0.05 -> travel 0.02), not close fully
        self.assertAlmostEqual(self.pos["gripper_left_finger_joint"], 0.02, delta=4e-3)
        self.assertLess(self.pos["gripper_left_finger_joint"], CLOSED - 0.01)
        before = cube_position()
        # Remove the posts: from now on only friction holds the cube (gravity acts on it).
        subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/remove", "--reqtype", "gz.msgs.Entity",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", 'name: "grasp_posts" type: MODEL'],
                       check=True, capture_output=True, timeout=30)
        self.spin_until(lambda: False, 1.5)
        held = cube_position()
        print(f"cube 1.5 s after removing the posts: z {held[2]:.4f} (was {before[2]:.4f})")
        self.assertLess(before[2] - held[2], 0.005)
        lift_q = [0.0, -0.2, 0.0, 0.2, 0.0, 0.0]
        res = self.plan(lift_q, execute=True, timeout=120.0)
        self.assertEqual(res.error_code.val, SUCCESS)
        self.spin_until(lambda: False, 1.5)
        after = cube_position()
        want = self.fk_link("gripper_tcp", [self.pos[j] for j in JOINTS])
        moved = sum((a - b) ** 2 for a, b in zip(after, held)) ** 0.5
        off = sum((a - b) ** 2 for a, b in zip(after, want)) ** 0.5
        print(f"after lift: cube moved {moved:.3f} m, distance cube-to-gripper_tcp {off:.3f} m")
        self.assertGreater(moved, 0.03)
        self.assertLess(off, 0.02)
        self.grip(0.0)
        self.spin_until(lambda: False, 1.5)
        released = cube_position()
        drop = after[2] - released[2]
        print(f"after open: cube dropped {drop:.3f} m")
        # released: the cube falls 2 cm onto the lower, now open finger (open gap 9 cm, cube 5 cm)
        self.assertGreater(drop, 0.015)
        self.plan([0.0] * 6, execute=True, timeout=120.0)

    def fk_link(self, link, q):
        from moveit_msgs.srv import GetPositionFK
        req = GetPositionFK.Request()
        req.header.frame_id = "world"
        req.fk_link_names = [link]
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = [float(x) for x in q]
        p = self.call(self.fk, req).pose_stamped[0].pose.position
        return [p.x, p.y, p.z]
