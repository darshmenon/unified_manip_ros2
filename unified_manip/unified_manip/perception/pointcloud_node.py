"""Point cloud -> object poses in the arm's base frame.

  ros2 run unified_manip perception --ros-args -p arm:=franka -p cloud_topic:=/camera/depth/color/points
Publishes ~/objects (PoseArray, top-down grasp poses) and ~/markers (MarkerArray).
"""
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud
from visualization_msgs.msg import Marker, MarkerArray

from .. import registry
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
        self.declare_parameter('crop', [-1.0, 1.0, -1.0, 1.0, -0.05, 0.8])  # in the base frame
        self.declare_parameter('voxel', 0.01)
        self.declare_parameter('plane_dist', 0.01)
        self.declare_parameter('cluster_tol', 0.03)
        self.declare_parameter('min_points', 30)
        self.declare_parameter('remove_table', True)
        self.arm = registry.load_arm(self.get_parameter('arm').value)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.poses = self.create_publisher(PoseArray, '~/objects', 10)
        self.markers = self.create_publisher(MarkerArray, '~/markers', 10)
        self.create_subscription(PointCloud2, self.get_parameter('cloud_topic').value, self._on_cloud, 1)

    def _on_cloud(self, msg):
        frame = self.arm.base_link or 'base_link'
        if msg.header.frame_id != frame:
            try:
                msg = do_transform_cloud(msg, self.tf.lookup_transform(frame, msg.header.frame_id, rclpy.time.Time()))
            except Exception as e:  # tf not ready yet
                self.get_logger().warn(f'no transform {msg.header.frame_id}->{frame}: {e}', throttle_duration_sec=5.0)
                return
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True).astype(np.float64)
        objs = detect(pts, crop=list(self.get_parameter('crop').value), voxel=self.get_parameter('voxel').value,
                      plane_dist=self.get_parameter('plane_dist').value, tol=self.get_parameter('cluster_tol').value,
                      min_points=self.get_parameter('min_points').value,
                      remove_table=self.get_parameter('remove_table').value)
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
