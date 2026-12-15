"""Point cloud -> object poses in the arm's base frame.

  ros2 run unified_manip perception --ros-args -p arm:=franka -p cloud_topic:=/camera/depth/color/points
Publishes ~/objects (PoseArray, top-down grasp poses) and ~/markers (MarkerArray).
"""
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .. import registry
from ..urdf_fk import link_poses
from .segmentation import detect


def yaw_to_quat(yaw, base):
    """Compose a rotation about world z (yaw) with the arm's base grasp orientation (x y z w)."""
    bx, by, bz, bw = base
    cz, sz = np.cos(yaw / 2), np.sin(yaw / 2)  # q_z = (0, 0, sz, cz); result = q_z * q_base
    return [cz * bx - sz * by, cz * by + sz * bx, cz * bz + sz * bw, cz * bw - sz * bz]


class Perception(Node):
    def __init__(self):
        super().__init__('perception')
        self.declare_parameter('arm', 'ur3')
        self.declare_parameter('cloud_topic', '/camera/depth/color/points')
        self.declare_parameter('crop', [-1.0, 1.0, -1.0, 1.0, -0.05, 0.30])  # base frame; zmax keeps the arm itself out of the cloud
        self.declare_parameter('exclude_radius', 0.2)  # ignore everything within this radius of the arm base
        self.declare_parameter('self_filter', True)    # drop points near the arm's own links (URDF + joint states)
        self.declare_parameter('self_radius', 0.10)
        self.declare_parameter('voxel', 0.01)
        self.declare_parameter('plane_dist', 0.01)
        self.declare_parameter('cluster_tol', 0.03)
        self.declare_parameter('min_points', 30)
        self.declare_parameter('remove_table', True)
        self.arm = registry.load_arm(self.get_parameter('arm').value)
        self.q = dict(zip(self.arm.joints, self.arm.home))
        paths = registry.description_paths(self.arm)
        self.urdf = ET.parse(paths[0]).getroot() if paths else None
        self.create_subscription(JointState, self.arm.joint_states_topic, self._on_js, 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.poses = self.create_publisher(PoseArray, '~/objects', 10)
        self.markers = self.create_publisher(MarkerArray, '~/markers', 10)
        self.create_subscription(PointCloud2, self.get_parameter('cloud_topic').value, self._on_cloud, 1)

    def _on_js(self, msg):
        self.q.update(zip(msg.name, msg.position))

    def _self_points(self):
        """Points along every link of the arm (in the arm base frame) at the current joint state."""
        if self.urdf is None or not self.get_parameter('self_filter').value:
            return None
        poses = link_poses(self.urdf, self.q)
        inv = np.linalg.inv(poses[self.arm.base_link])
        pts = []
        for j in self.urdf.findall('joint'):
            if j.find('parent') is None:
                continue
            a, b = poses.get(j.find('parent').get('link')), poses.get(j.find('child').get('link'))
            if a is None or b is None:
                continue
            for t in np.linspace(0.0, 1.0, 10):
                pts.append((inv @ np.append(a[:3, 3] * (1 - t) + b[:3, 3] * t, 1.0))[:3])
        return np.array(pts)

    def _on_cloud(self, msg):
        frame = self.arm.base_link or 'base_link'
        # read xyz only: real and simulated clouds carry extra fields (rgb, padding) that break whole-cloud helpers
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True).astype(np.float64)
        if msg.header.frame_id != frame:
            try:
                tf = self.tf.lookup_transform(frame, msg.header.frame_id, rclpy.time.Time()).transform
            except Exception as e:  # tf not ready yet
                self.get_logger().warn(f'no transform {msg.header.frame_id}->{frame}: {e}', throttle_duration_sec=5.0)
                return
            q = tf.rotation
            R = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            pts = pts @ R.T + np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        objs = detect(pts, crop=list(self.get_parameter('crop').value), voxel=self.get_parameter('voxel').value,
                      plane_dist=self.get_parameter('plane_dist').value, tol=self.get_parameter('cluster_tol').value,
                      min_points=self.get_parameter('min_points').value,
                      remove_table=self.get_parameter('remove_table').value,
                      exclude_radius=self.get_parameter('exclude_radius').value,
                      self_points=self._self_points(), self_radius=self.get_parameter('self_radius').value)
        out = PoseArray()
        out.header.frame_id = frame
        out.header.stamp = msg.header.stamp
        marks = MarkerArray()
        for i, o in enumerate(objs):
            p = Pose()
            p.position.x, p.position.y, p.position.z = (float(v) for v in (*o.centroid[:2], o.top))
            q = yaw_to_quat(o.yaw, self.arm.grasp_orientation)
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in q)
            out.poses.append(p)
            m = Marker(ns='objects', id=i, type=Marker.CUBE, action=Marker.ADD)
            m.header = out.header
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in o.centroid)
            m.scale.x, m.scale.y, m.scale.z = (float(max(v, 0.01)) for v in o.size)
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.8, 0.2, 0.6
            marks.markers.append(m)
        self.poses.publish(out)
        self.markers.publish(marks)


def main():
    rclpy.init()
    rclpy.spin(Perception())
