#!/usr/bin/env python3
"""Arm-agnostic pick-and-place smoke test in the fake simulator.

Starts the full stack for one arm, picks a point just below its home tool pose (so it is reachable by
construction) and places it 10 cm to the side. Prints DONE or the failing step.

  python3 tools/check_pick_place.py ur5e                       # fake kinematic simulator
  CONTROLLERS=ros2_control python3 tools/check_pick_place.py ur5e   # real ros2_control controllers, mock hardware
"""
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from unified_manip import registry

name = sys.argv[1]
arm = registry.load_arm(name)
if not registry.description_paths(arm):
    print(f'{name:18s} SKIP (no URDF)')
    sys.exit(0)

stack = subprocess.Popen(['ros2', 'launch', 'unified_manip', 'pick_place.launch.py', f'arm:={name}',
                          f'controllers:={os.environ.get("CONTROLLERS", "fake")}'],
                         stdout=open(f'/tmp/claude-1000/pp_{name}.log', 'w'), stderr=subprocess.STDOUT,
                         preexec_fn=os.setsid)
rclpy.init()
node = rclpy.create_node('check_pick_place')
buf = Buffer()
TransformListener(buf, node)
status = []
node.create_subscription(String, '/pick_place/status', lambda m: status.append(m.data), 10)
pub = node.create_publisher(PoseArray, '/pick_place/goal', 1)


def spin(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


result = 'FAIL (no tf from home pose)'
try:
    spin(12)
    tf = None
    for _ in range(20):
        try:
            tf = buf.lookup_transform(arm.base_link, arm.tip_link, rclpy.time.Time())
            break
        except Exception:
            spin(0.5)
    if tf:
        t, r = tf.transform.translation, tf.transform.rotation
        top = t.z - 0.10 - float(arm.gripper.get('tcp_offset', 0.0))  # pre-grasp is exactly the home tool height
        pick, place = Pose(), Pose()
        pick.position.x, pick.position.y, pick.position.z = t.x, t.y, top
        place.position.x, place.position.y, place.position.z = t.x, t.y + 0.10, top
        pick.orientation = place.orientation = r
        msg = PoseArray(poses=[pick, place])
        msg.header.frame_id = arm.base_link
        pub.publish(msg)
        for _ in range(520):
            spin(0.25)
            if any(s == 'DONE' or s.startswith('FAIL') for s in status):
                break
        result = next((s for s in status if s == 'DONE' or s.startswith('FAIL')), 'FAIL (timeout)')
        if result == 'DONE':
            result = 'OK (' + ', '.join(s[3:] for s in status if s.startswith('ok ')) + ')'
finally:
    os.killpg(os.getpgid(stack.pid), signal.SIGINT)
print(f'{name:18s} {result}', flush=True)
os._exit(0)
