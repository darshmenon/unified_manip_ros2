from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ..base import ControllerPlugin


class JointTrajectoryController(ControllerPlugin):
    """Publishes to a ros2_control joint_trajectory_controller."""

    def __init__(self, node, arm):
        super().__init__(node, arm)
        self.pub = node.create_publisher(JointTrajectory, arm.trajectory_topic, 10)

    def execute(self, waypoints, times):
        msg = JointTrajectory(joint_names=list(self.arm.joints))
        for q, t in zip(waypoints, times):
            sec = int(t)
            msg.points.append(JointTrajectoryPoint(
                positions=[float(x) for x in q],
                time_from_start=Duration(sec=sec, nanosec=int((t - sec) * 1e9))))
        self.pub.publish(msg)

    def shutdown(self):
        self.node.destroy_publisher(self.pub)
