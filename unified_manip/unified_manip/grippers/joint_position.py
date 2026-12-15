from std_msgs.msg import Float64MultiArray

from ..base import GripperPlugin


class JointPositionGripper(GripperPlugin):
    """gripper: {plugin: joint_position, topic: /gripper_controller/commands, open: [0.04], closed: [0.0]}"""

    def __init__(self, node, arm):
        super().__init__(node, arm)
        self.pub = node.create_publisher(Float64MultiArray, arm.gripper['topic'], 10)

    def open(self):
        self.pub.publish(Float64MultiArray(data=[float(x) for x in self.arm.gripper['open']]))

    def close(self):
        self.pub.publish(Float64MultiArray(data=[float(x) for x in self.arm.gripper['closed']]))
