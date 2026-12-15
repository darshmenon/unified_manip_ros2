import time

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
from rclpy.action import ActionClient

from ..base import PlannerPlugin


class MoveItPlanner(PlannerPlugin):
    """Plan-only request to move_group; returns the planned joint trajectory."""

    def __init__(self, node, arm):
        super().__init__(node, arm)
        self.client = ActionClient(node, MoveGroup, 'move_action')

    def plan(self, start, goal):
        if not self.client.wait_for_server(timeout_sec=2.0):
            self.node.get_logger().error('move_group action server not available')
            return None
        req = MotionPlanRequest(group_name=self.arm.moveit_group, num_planning_attempts=3,
                                allowed_planning_time=2.0,
                                max_velocity_scaling_factor=0.3, max_acceleration_scaling_factor=0.3)
        req.goal_constraints.append(Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=float(q), tolerance_above=1e-3,
                            tolerance_below=1e-3, weight=1.0)
            for j, q in zip(self.arm.joints, goal)]))
        goal_msg = MoveGroup.Goal(request=req)
        goal_msg.planning_options.plan_only = True
        fut = self.client.send_goal_async(goal_msg)
        deadline = time.time() + 5.0
        while not fut.done() and time.time() < deadline:
            time.sleep(0.01)
        if not fut.done():
            self.node.get_logger().error('move_group did not answer the goal request in time')
            return None
        if not fut.result().accepted:
            self.node.get_logger().error('move_group rejected the goal')
            return None
        res_fut = fut.result().get_result_async()
        while not res_fut.done() and time.time() < deadline + 5.0:
            time.sleep(0.01)
        if not res_fut.done():
            self.node.get_logger().error('move_group did not return a result in time')
            return None
        res = res_fut.result().result
        if res.error_code.val != 1:
            self.node.get_logger().error(f'moveit error code {res.error_code.val} (see moveit_msgs/MoveItErrorCodes)')
            return None
        pts = res.planned_trajectory.joint_trajectory.points
        order = res.planned_trajectory.joint_trajectory.joint_names
        idx = [order.index(j) for j in self.arm.joints]
        return ([[p.positions[i] for i in idx] for p in pts],
                [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in pts])
