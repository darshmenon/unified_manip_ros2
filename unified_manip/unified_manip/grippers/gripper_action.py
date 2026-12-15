from control_msgs.action import GripperCommand
from rclpy.action import ActionClient

from ..base import GripperPlugin


class GripperActionGripper(GripperPlugin):
    """gripper: {plugin: gripper_action, action: /gripper_controller/gripper_cmd, open: 0.04, closed: 0.0, max_effort: 20}"""

    def __init__(self, node, arm):
        super().__init__(node, arm)
        self.client = ActionClient(node, GripperCommand, arm.gripper['action'])

    def _send(self, position):
        if not self.client.wait_for_server(timeout_sec=2.0):
            self.node.get_logger().error('gripper action server not available')
            return
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(self.arm.gripper.get('max_effort', 20.0))
        self.client.send_goal_async(goal)

    def open(self):
        self._send(self.arm.gripper['open'])

    def close(self):
        self._send(self.arm.gripper['closed'])
