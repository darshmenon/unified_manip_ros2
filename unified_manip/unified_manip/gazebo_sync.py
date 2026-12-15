"""Mirrors the arm into Gazebo: /joint_states -> link poses (FK from the URDF) -> gz set_pose_vector.
Also carries the red box between the 'grasp' and 'place' steps reported on /pick_place/status.

  ros2 run unified_manip gazebo_sync --ros-args -p arm:=franka
Needs a world made by gazebo_camera.launch.py (one static model per arm link) and PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python
if the system protobuf is newer than the gz Python messages."""
import os
import xml.etree.ElementTree as ET

os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')
os.environ.setdefault('GZ_IP', '127.0.0.1')

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from gz.msgs10.boolean_pb2 import Boolean  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node as GzNode  # noqa: E402
from rclpy.node import Node  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from . import registry  # noqa: E402
from .urdf_fk import link_poses  # noqa: E402


class GazeboSync(Node):
    def __init__(self):
        super().__init__('gazebo_sync')
        self.declare_parameter('arm', 'franka')
        self.declare_parameter('world', 'tabletop')
        self.declare_parameter('carried', 'red_box')
        self.arm = registry.load_arm(self.get_parameter('arm').value)
        self.root = ET.parse(registry.description_paths(self.arm)[0]).getroot()
        self.links = [l.get('name') for l in self.root.findall('link') if l.findall('visual')]
        self.q = dict(zip(self.arm.joints, self.arm.home))
        self.carried = self.get_parameter('carried').value
        self.attached = False
        self.box_pose = None  # pose the box rests at when not carried
        self.gz = GzNode()
        self.service = f'/world/{self.get_parameter("world").value}/set_pose_vector/blocking'
        self.create_subscription(JointState, self.arm.joint_states_topic, self._on_js, 10)
        self.create_subscription(String, '/pick_place/status', self._on_status, 10)
        self.create_timer(0.05, self._tick)

    def _on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.q[n] = p

    def _on_status(self, msg):
        if msg.data == 'ok grasp':
            self.attached = True
        elif msg.data in ('ok place', 'DONE') or msg.data.startswith('FAIL'):
            self.attached = False

    @staticmethod
    def _fill(p, name, T):
        p.name = name
        p.position.x, p.position.y, p.position.z = (float(v) for v in T[:3, 3])
        qx, qy, qz, qw = Rotation.from_matrix(T[:3, :3]).as_quat()
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = qx, qy, qz, qw

    def _tick(self):
        poses = link_poses(self.root, self.q)
        req = Pose_V()
        for l in self.links:
            if l in poses:
                self._fill(req.pose.add(), f'arm_{l}', poses[l])
        if self.attached:
            T = np.eye(4)
            T[:3, 3] = poses[self.arm.tip_link][:3, 3] + [0.0, 0.0, -0.03 - float(self.arm.gripper.get('tcp_offset', 0.0))]
            T[:3, :3] = Rotation.from_euler('z', Rotation.from_matrix(poses[self.arm.tip_link][:3, :3]).as_euler('zyx')[0]).as_matrix()
            self._fill(req.pose.add(), self.carried, T)
        self.gz.request(self.service, req, Pose_V, Boolean, 200)


def main():
    rclpy.init()
    rclpy.spin(GazeboSync())
