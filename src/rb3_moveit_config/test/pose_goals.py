"""Shared helpers: pose goals for tool_tcp and planning-scene boxes (simulation / fake only)."""
from geometry_msgs.msg import Pose
from moveit_msgs.msg import Constraints, OrientationConstraint, PositionConstraint
from moveit_msgs.srv import GetPositionIK
from shape_msgs.msg import SolidPrimitive

from moveit_checks import JOINTS, MoveItBase

CONTROL_FAILED = -4
INVALID_MOTION_PLAN = -2
RETRY_CODES = (CONTROL_FAILED, INVALID_MOTION_PLAN)
TOOL_DOWN = (1.0, 0.0, 0.0, 0.0)   # tool_tcp z axis pointing world -z


class PoseGoalMixin(MoveItBase):
    def add_box(self, name, size, xyz):
        """MoveIt does not know the Gazebo world: add a box so plans keep clear of it."""
        from moveit_msgs.msg import CollisionObject, PlanningScene
        from moveit_msgs.srv import ApplyPlanningScene
        box = CollisionObject()
        box.header.frame_id = "world"
        box.id = name
        box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = xyz
        pose.orientation.w = 1.0
        box.primitive_poses = [pose]
        box.operation = CollisionObject.ADD
        req = ApplyPlanningScene.Request()
        req.scene = PlanningScene(is_diff=True)
        req.scene.world.collision_objects = [box]
        self.assertTrue(self.call(self.scene, req).success)

    def pose_goal(self, xyz, quat=TOOL_DOWN, tol=0.003, execute=True, timeout=120.0, pipeline="ompl", planner=""):
        """Move tool_tcp to xyz (world) with z pointing down, through the arm group."""
        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = "world"
        pc.link_name = "tool_tcp"
        box = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[tol])
        pc.constraint_region.primitives = [box]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = xyz
        pose.orientation.w = 1.0
        pc.constraint_region.primitive_poses = [pose]
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = "world"
        oc.link_name = "tool_tcp"
        oc.orientation.x, oc.orientation.y, oc.orientation.z, oc.orientation.w = quat
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = 0.05
        oc.weight = 1.0
        c.position_constraints = [pc]
        c.orientation_constraints = [oc]
        res = self.plan(None, execute=execute, timeout=timeout, constraints=c, pipeline=pipeline, planner=planner)
        for attempt in (1, 2):
            if not (execute and res.error_code.val in RETRY_CODES):
                break
            # Gazebo only: the controller sometimes aborts a move at the 0.1 rad path tolerance (CONTROL_FAILED), and
            # a plan is sometimes rejected as invalid (cause of both not found). The arm just stops (or has not
            # moved); plan again from where it is.
            print(f"error {res.error_code.val} moving to {xyz}; retry {attempt} from the current state")
            self.spin_until(lambda: False, 1.0)
            res = self.plan(None, execute=execute, timeout=timeout, constraints=c, pipeline=pipeline, planner=planner)
        return res

    def ik_solution(self, xyz, quat=TOOL_DOWN, seed=None, avoid_collisions=True):
        """IK for tool_tcp at xyz in world (collision-checked against the scene by default); 6 joints or None."""
        if not hasattr(self, "ik_srv"):
            type(self).ik_srv = self.node.create_client(GetPositionIK, "/compute_ik")
            self.assertTrue(self.ik_srv.wait_for_service(timeout_sec=30.0))
        req = GetPositionIK.Request()
        ik = req.ik_request
        ik.group_name = "arm"
        ik.ik_link_name = "tool_tcp"
        ik.avoid_collisions = bool(avoid_collisions)
        ik.robot_state.joint_state.name = JOINTS
        ik.robot_state.joint_state.position = [float(q) for q in (seed if seed is not None else self.current())]
        ik.pose_stamped.header.frame_id = "world"
        p = ik.pose_stamped.pose
        p.position.x, p.position.y, p.position.z = (float(v) for v in xyz)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = quat
        ik.timeout.sec = 1
        res = self.call(self.ik_srv, req, timeout=30.0)
        if res.error_code.val != 1:
            return None
        sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return [sol[j] for j in JOINTS]
