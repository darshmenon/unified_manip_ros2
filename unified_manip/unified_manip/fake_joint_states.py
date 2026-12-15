"""Tiny stand-in for a simulator: publishes /joint_states and follows JointTrajectory commands on the arm's
trajectory topic (linear interpolation between points). Lets MoveIt, manager and pick-place run with no sim."""
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory

from . import registry


class FakeJointStates(Node):
    def __init__(self):
        super().__init__('fake_joint_states')
        self.declare_parameter('arm', 'ur3')
        self.arm = registry.load_arm(self.get_parameter('arm').value)
        extra = []
        paths = registry.description_paths(self.arm)
        if paths:
            extra = [j.get('name') for j in ET.parse(paths[0]).getroot().findall('joint')
                     if j.get('type') in ('revolute', 'continuous', 'prismatic')
                     and j.find('mimic') is None and j.get('name') not in self.arm.joints]
        self.names = self.arm.joints + extra
        self.q = [float(x) for x in self.arm.home] + [0.0] * len(extra)
        self.traj = None
        self.t0 = None
        self.pub = self.create_publisher(JointState, self.arm.joint_states_topic, 10)
        self.create_subscription(JointTrajectory, self.arm.trajectory_topic, self._on_traj, 10)
        # gripper: follow open/close commands on the arm's gripper topic (fingers ramp at 0.4 per second)
        g = self.arm.gripper if self.arm.gripper.get('plugin') == 'joint_position' else {}
        self.finger_idx = [self.names.index(j) for j in g.get('joints', []) if j in self.names]
        self.finger_target = {i: self.q[i] for i in self.finger_idx}
        if g:
            self.create_subscription(Float64MultiArray, g['topic'], self._on_gripper, 10)
        self.create_timer(0.02, self._tick)

    def _on_gripper(self, msg):
        for i, v in zip(self.finger_idx, msg.data):
            self.finger_target[i] = float(v)

    def _on_traj(self, msg):
        idx = [msg.joint_names.index(j) for j in self.arm.joints if j in msg.joint_names]
        if len(idx) != self.arm.dof or not msg.points:
            return
        pts = [(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9, [p.positions[i] for i in idx])
               for p in msg.points]
        self.traj = [(0.0, list(self.q[:self.arm.dof]))] + pts
        self.t0 = self.get_clock().now()

    def _tick(self):
        if self.traj:
            t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
            if t >= self.traj[-1][0]:
                self.q[:self.arm.dof] = list(self.traj[-1][1])
                self.traj = None
            else:
                k = next(i for i in range(1, len(self.traj)) if self.traj[i][0] > t)
                (ta, qa), (tb, qb) = self.traj[k - 1], self.traj[k]
                a = (t - ta) / max(tb - ta, 1e-9)
                self.q[:self.arm.dof] = [x + a * (y - x) for x, y in zip(qa, qb)]
        for i, tgt in self.finger_target.items():
            self.q[i] += max(-0.008, min(0.008, tgt - self.q[i]))
        self.pub.publish(JointState(header=_stamp(self), name=self.names, position=list(self.q)))


def _stamp(node):
    from std_msgs.msg import Header
    return Header(stamp=node.get_clock().now().to_msg())


def main():
    rclpy.init()
    rclpy.spin(FakeJointStates())
