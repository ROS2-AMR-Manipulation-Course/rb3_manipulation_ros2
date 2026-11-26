"""Gripper checks for the PLACEHOLDER gripper (rb3_gripper) on fake hardware and Gazebo. Never touches a real robot."""
from control_msgs.action import GripperCommand
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient

from moveit_checks import JOINTS, SUCCESS, MoveItBase

LEFT, RIGHT = "gripper_left_finger_joint", "gripper_right_finger_joint"
CLOSED = 0.035   # joint upper limit (placeholder)


class GripperBase(MoveItBase):
    @classmethod
    def setup_node(cls):
        super().setup_node()
        cls.gcmd = ActionClient(cls.node, GripperCommand, "/gripper_controller/gripper_cmd")
        cls.lc = cls.node.create_client(ListControllers, "/controller_manager/list_controllers")

    def wait_gripper(self):
        self.wait_ready()
        self.assertTrue(self.gcmd.wait_for_server(timeout_sec=60.0), "gripper_cmd action missing")
        self.assertTrue(self.spin_until(lambda: LEFT in self.pos and RIGHT in self.pos, 20.0))

    def grip(self, position, effort=10.0, timeout=30.0):
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(effort)
        fut = self.gcmd.send_goal_async(goal)
        self.assertTrue(self.spin_until(fut.done, 10.0))
        handle = fut.result()
        self.assertTrue(handle.accepted)
        rf = handle.get_result_async()
        self.assertTrue(self.spin_until(rf.done, timeout), "gripper goal timed out")
        self.spin_until(lambda: False, 0.5)
        return rf.result().result


class GripperChecks(GripperBase):
    """Open/close/limits/MoveIt tests."""

    def test_g01_gripper_controller_active(self):
        self.wait_gripper()
        res = self.call(self.lc, ListControllers.Request())
        states = {c.name: c.state for c in res.controller}
        print(f"controllers: {states}")
        self.assertEqual(states.get("gripper_controller"), "active")
        self.assertEqual(states.get("joint_trajectory_controller"), "active")

    def test_g02_tcp_frames_zero_pose(self):
        self.wait_gripper()
        # flange tcp (upstream) and the grasp centre 0.082 m further along the tool axis (link6 -y)
        self.assertAlmostEqual(self.tcp_position([0.0] * 6)[1], -0.2074, delta=1e-3)
        req = self._fk_request("gripper_tcp")
        res = self.call(self.fk, req)
        p = res.pose_stamped[0].pose.position
        print(f"gripper_tcp at zero pose: ({p.x:.4f}, {p.y:.4f}, {p.z:.4f})")
        for got, want in zip((p.x, p.y, p.z), (0.0, -0.2894, 1.3692)):
            self.assertAlmostEqual(got, want, delta=1e-3)

    def _fk_request(self, link):
        from moveit_msgs.srv import GetPositionFK
        req = GetPositionFK.Request()
        req.header.frame_id = "world"
        req.fk_link_names = [link]
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = [0.0] * 6
        return req

    def test_g03_close_open_and_mimic(self):
        self.wait_gripper()
        r = self.grip(CLOSED)
        print(f"close: left={self.pos[LEFT]:.4f} right={self.pos[RIGHT]:.4f} reached={r.reached_goal} stalled={r.stalled}")
        self.assertAlmostEqual(self.pos[LEFT], CLOSED, delta=2e-3)
        self.assertAlmostEqual(self.pos[RIGHT], self.pos[LEFT], delta=2e-3)   # mimic
        self.grip(0.0)
        print(f"open: left={self.pos[LEFT]:.4f} right={self.pos[RIGHT]:.4f}")
        self.assertAlmostEqual(self.pos[LEFT], 0.0, delta=2e-3)
        self.assertAlmostEqual(self.pos[RIGHT], 0.0, delta=2e-3)

    def test_g04_partial_width(self):
        self.wait_gripper()
        self.grip(0.02)
        print(f"partial: left={self.pos[LEFT]:.4f} right={self.pos[RIGHT]:.4f}")
        self.assertAlmostEqual(self.pos[LEFT], 0.02, delta=2e-3)
        self.assertAlmostEqual(self.pos[RIGHT], 0.02, delta=2e-3)
        self.grip(0.0)

    def test_g05_out_of_range_never_exceeds_limit(self):
        self.wait_gripper()
        try:
            r = self.grip(0.06, timeout=15.0)
            print(f"command 0.06 (limit {CLOSED}): left={self.pos[LEFT]:.4f} reached={r.reached_goal} stalled={r.stalled}")
        except AssertionError as e:
            print(f"command 0.06: {e}; left={self.pos[LEFT]:.4f}")
        self.assertLessEqual(self.pos[LEFT], CLOSED + 1e-3)
        self.assertLessEqual(self.pos[RIGHT], CLOSED + 1e-3)
        self.grip(0.0)

    def test_g06_moveit_named_states(self):
        self.wait_gripper()
        res = self.plan([CLOSED], execute=True, group="gripper", joints=[LEFT], timeout=60.0)
        self.assertEqual(res.error_code.val, SUCCESS, "MoveIt close failed")
        self.spin_until(lambda: False, 1.0)
        print(f"MoveIt 'closed': left={self.pos[LEFT]:.4f}")
        self.assertAlmostEqual(self.pos[LEFT], CLOSED, delta=3e-3)
        res = self.plan([0.0], execute=True, group="gripper", joints=[LEFT], timeout=60.0)
        self.assertEqual(res.error_code.val, SUCCESS, "MoveIt open failed")
        self.spin_until(lambda: False, 1.0)
        print(f"MoveIt 'open': left={self.pos[LEFT]:.4f}")
        self.assertAlmostEqual(self.pos[LEFT], 0.0, delta=3e-3)
