import time

from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, JointConstraint, MotionPlanRequest,
                             OrientationConstraint, PositionConstraint)
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from shape_msgs.msg import SolidPrimitive

from ..base import PlannerPlugin


class MoveItPlanner(PlannerPlugin):
    """Plan-only requests to move_group. plan() takes a joint goal, plan_pose() a tool pose in base_link.

    Blocks while waiting, so the owning node must spin on a MultiThreadedExecutor."""

    def __init__(self, node, arm):
        super().__init__(node, arm)
        self.client = ActionClient(node, MoveGroup, 'move_action', callback_group=ReentrantCallbackGroup())

    def plan(self, start, goal):
        c = Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=float(q), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0)
            for j, q in zip(self.arm.joints, goal)])
        return self._plan(c)

    def plan_pose(self, position, quaternion, pos_tol=0.002, ori_tol=0.02):
        """position [x y z] and quaternion [x y z w] of arm.tip_link in arm.base_link."""
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in position)
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (float(v) for v in quaternion)
        region = BoundingVolume(primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol])],
                                primitive_poses=[pose])
        c = Constraints()
        c.position_constraints.append(PositionConstraint(
            header=_header(self.arm.base_link), link_name=self.arm.tip_link, constraint_region=region, weight=1.0))
        if self.arm.dof >= 6:  # a 5-joint arm cannot hold a full 6D pose, so it gets position-only goals
            c.orientation_constraints.append(OrientationConstraint(
                header=_header(self.arm.base_link), link_name=self.arm.tip_link, orientation=pose.orientation,
                absolute_x_axis_tolerance=ori_tol, absolute_y_axis_tolerance=ori_tol,
                absolute_z_axis_tolerance=ori_tol, weight=1.0))
        return self._plan(c)

    def _plan(self, constraints, timeout=10.0):
        log = self.node.get_logger()
        if not self.client.wait_for_server(timeout_sec=20.0):  # move_group takes a while to load big meshes
            log.error('move_group action server not available')
            return None
        req = MotionPlanRequest(group_name=self.arm.moveit_group, num_planning_attempts=5,
                                allowed_planning_time=3.0,
                                max_velocity_scaling_factor=0.3, max_acceleration_scaling_factor=0.3)
        req.goal_constraints.append(constraints)
        goal_msg = MoveGroup.Goal(request=req)
        goal_msg.planning_options.plan_only = True
        fut = self.client.send_goal_async(goal_msg)
        deadline = time.time() + timeout
        while not fut.done() and time.time() < deadline:
            time.sleep(0.01)
        if not fut.done():
            log.error('move_group did not answer the goal request in time')
            return None
        if not fut.result().accepted:
            log.error('move_group rejected the goal')
            return None
        res_fut = fut.result().get_result_async()
        while not res_fut.done() and time.time() < deadline + 5.0:
            time.sleep(0.01)
        if not res_fut.done():
            log.error('move_group did not return a result in time')
            return None
        res = res_fut.result().result
        if res.error_code.val != 1:
            log.error(f'moveit error code {res.error_code.val} (moveit_msgs/MoveItErrorCodes)')
            return None
        traj = res.planned_trajectory.joint_trajectory
        idx = [traj.joint_names.index(j) for j in self.arm.joints]
        return ([[p.positions[i] for i in idx] for p in traj.points],
                [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points])


def _header(frame):
    from std_msgs.msg import Header
    return Header(frame_id=frame)
