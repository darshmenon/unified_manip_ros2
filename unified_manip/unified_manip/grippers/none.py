from ..base import GripperPlugin


class NoGripper(GripperPlugin):
    """For arms or sims without a gripper: logs and returns."""

    def open(self):
        self.node.get_logger().info('gripper open (no gripper configured)')

    def close(self):
        self.node.get_logger().info('gripper close (no gripper configured)')
