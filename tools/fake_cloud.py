#!/usr/bin/env python3
"""Publish a synthetic tabletop cloud (table plane + one box) in a given frame, for testing perception without a camera.

  python3 tools/fake_cloud.py --frame fr3_link0 --box 0.45 0.0 0.05
"""
import argparse

import numpy as np
import rclpy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

ap = argparse.ArgumentParser()
ap.add_argument('--frame', default='base_link')
ap.add_argument('--topic', default='/camera/depth/color/points')
ap.add_argument('--box', nargs=3, type=float, default=[0.45, 0.0, 0.05], help='box center x y z (z = half height; table at z=0)')
args = ap.parse_args()

rng = np.random.default_rng(0)
table = np.c_[rng.uniform(0.1, 0.8, 6000), rng.uniform(-0.5, 0.5, 6000), np.zeros(6000)]
c = np.array(args.box)
half = np.array([0.03, 0.03, c[2]])
box = rng.uniform(c - half, c + half, (1200, 3))
pts = np.vstack([table, box]).astype(np.float32)

rclpy.init()
node = rclpy.create_node('fake_cloud')
pub = node.create_publisher(PointCloud2, args.topic, 1)


def tick():
    h = Header(frame_id=args.frame, stamp=node.get_clock().now().to_msg())
    pub.publish(point_cloud2.create_cloud_xyz32(h, pts))


node.create_timer(0.5, tick)
rclpy.spin(node)
