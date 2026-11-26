"""Checks for the PLACEHOLDER tools (rb3_gripper tool selector) on fake hardware. Never touches a real robot."""
import math

from controller_manager_msgs.srv import ListControllers
from moveit_msgs.srv import GetPositionFK

from moveit_checks import GOAL_A, HOME, JOINTS, SUCCESS, MoveItBase

TCP_FRAME = {"two_finger": "gripper_tcp", "vacuum": "vacuum_tcp", "marker": "marker_tcp"}
# distance flange `tcp` -> tool tip along the tool axis (link6 -y), from the placeholder xacros
OFFSET = {"two_finger": 0.082, "vacuum": 0.071, "marker": 0.1553}  # marker: pen tip is 0.136 m below the axis too, see marker_tool.xacro


class ToolChecks(MoveItBase):
    """Subclass sets TOOL and exec_tol; calls setup_node() / teardown_node()."""
    TOOL = ""
    exec_tol = 3e-2

    @classmethod
    def setup_node(cls):
        super().setup_node()
        cls.lc = cls.node.create_client(ListControllers, "/controller_manager/list_controllers")

    def link_position(self, link, q):
        req = GetPositionFK.Request()
        req.header.frame_id = "world"
        req.fk_link_names = [link]
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = [float(x) for x in q]
        res = self.call(self.fk, req)
        self.assertEqual(res.error_code.val, SUCCESS)
        p = res.pose_stamped[0].pose.position
        return p.x, p.y, p.z

    def test_01_controllers(self):
        self.wait_ready()
        self.assertTrue(self.lc.wait_for_service(timeout_sec=30.0))
        want = {"joint_state_broadcaster", "joint_trajectory_controller"}
        if self.TOOL == "two_finger":
            want.add("gripper_controller")

        def active_now():
            res = self.call(self.lc, ListControllers.Request())
            return {c.name for c in res.controller if c.state == "active"}

        self.spin_until(lambda: want <= active_now(), 60.0)
        self.spin_until(lambda: False, 3.0)  # a gripper_controller must not appear later for the other tools
        active = active_now()
        self.assertTrue({"joint_state_broadcaster", "joint_trajectory_controller"} <= active, active)
        self.assertEqual("gripper_controller" in active, self.TOOL == "two_finger", active)

    def test_02_tool_tcp_frame(self):
        self.wait_ready()
        if self.TOOL == "none":
            return  # no tool, no tool_tcp frame
        tool = self.link_position("tool_tcp", HOME)
        tip = self.link_position(TCP_FRAME[self.TOOL], HOME)
        for a, b in zip(tool, tip):
            self.assertAlmostEqual(a, b, delta=1e-4, msg="tool_tcp must coincide with the tool's own tcp frame")
        flange = self.link_position("tcp", HOME)
        d = [t - f for t, f in zip(tool, flange)]
        self.assertAlmostEqual(math.sqrt(sum(x * x for x in d)), OFFSET[self.TOOL], delta=2e-4)
        # tool axis is link6 -y: at the zero pose that is world -y
        if self.TOOL == "marker":
            # pen tip: 0.075 m along the tool axis (world -y) and 0.136 m below it (world -z): pen points down at home
            want = (0.0, -0.075, -0.136)
        else:
            want = (0.0, -OFFSET[self.TOOL], 0.0)
        for got, w in zip(d, want):
            self.assertAlmostEqual(got, w, delta=2e-4)

    def test_03_zero_pose_collision_free(self):
        self.wait_ready()
        from moveit_msgs.srv import GetStateValidity
        req = GetStateValidity.Request()
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = HOME
        req.group_name = "arm"
        res = self.call(self.valid, req)
        self.assertTrue(res.valid, [(c.contact_body_1, c.contact_body_2) for c in res.contacts])

    def test_04_plan_and_execute(self):
        self.wait_ready()
        res = self.plan(GOAL_A, execute=True)
        self.assertEqual(res.error_code.val, SUCCESS)
        self.spin_until(lambda: False, 1.0)
        for j, v in zip(JOINTS, GOAL_A):
            self.assertAlmostEqual(self.pos[j], v, delta=self.exec_tol)
        res = self.plan(HOME, execute=True)
        self.assertEqual(res.error_code.val, SUCCESS)
