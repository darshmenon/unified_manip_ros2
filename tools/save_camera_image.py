#!/usr/bin/env python3
"""Save one frame from a sensor_msgs/Image topic as PNG (works headless).

  python3 tools/save_camera_image.py /overview docs/images/gazebo_overview.png
  python3 tools/save_camera_image.py /camera/depth_image depth.png      # 32FC1 depth is scaled to 8 bit
"""
import sys

import numpy as np
import rclpy
from PIL import Image
from sensor_msgs.msg import Image as Img

topic, out = sys.argv[1:3]
rclpy.init()
node = rclpy.create_node('save_camera_image')
got = []
node.create_subscription(Img, topic, got.append, 1)
for _ in range(400):
    rclpy.spin_once(node, timeout_sec=0.05)
    if got:
        break
if not got:
    sys.exit(f'no image on {topic}')
m = got[0]
if m.encoding in ('rgb8', 'bgr8'):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    a = a[:, :, ::-1] if m.encoding == 'bgr8' else a
elif m.encoding == '32FC1':
    d = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
    ok = np.isfinite(d)
    lo, hi = d[ok].min(), d[ok].max()
    a = np.where(ok, 255 - (d - lo) / max(hi - lo, 1e-6) * 255, 0).astype(np.uint8)
else:
    sys.exit(f'unsupported encoding {m.encoding}')
Image.fromarray(a).save(out, optimize=True)
print(f'saved {out} {m.width}x{m.height} {m.encoding}')
