#!/usr/bin/env python3
"""For each arm: headless Gazebo scene (arm at home pose) + perception on the simulated depth camera. Passes when the
highest detected object is the red box, at the known position (object_x, 0), within 3 cm.

  python3 tools/check_gazebo_perception.py [arm ...]
"""
import glob
import os
import re
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseArray

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT + '/unified_manip')
from unified_manip import registry  # noqa: E402
from unified_manip.gazebo_world import build_world  # noqa: E402


def check(name, dom):
    arm = registry.load_arm(name)
    obj_y = build_world(name)[1]['object_y']
    env = dict(os.environ, ROS_DOMAIN_ID=str(dom), PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION='python')
    os.environ['ROS_DOMAIN_ID'] = str(dom)
    procs = [subprocess.Popen(c, env=env, stdout=open(f'/tmp/claude-1000/gp_{name}_{i}.log', 'w'), stderr=subprocess.STDOUT,
                              preexec_fn=os.setsid) for i, c in enumerate((
        ['ros2', 'launch', 'unified_manip', 'gazebo_camera.launch.py', f'arm:={name}', 'sync:=false'],
        ['ros2', 'run', 'unified_manip', 'perception', '--ros-args', '-p', f'arm:={name}', '-p', 'cloud_topic:=/camera/points']))]
    got = []
    rclpy.init()
    node = rclpy.create_node('gp')
    node.create_subscription(PoseArray, '/perception/objects', got.append, 1)
    end = time.time() + 40
    while time.time() < end and not got:
        rclpy.spin_once(node, timeout_sec=0.2)
    time.sleep(0.5)
    rclpy.spin_once(node, timeout_sec=0.5)
    result = 'FAIL (no objects)'
    if got:
        pts = [(p.position.x, p.position.y, p.position.z) for p in got[-1].poses]
        top = pts[0] if pts else None
        if top and abs(top[0] - arm.object_x) < 0.03 and abs(top[1] - obj_y) < 0.03:
            result = f'OK ({len(pts)} objects, box at x={top[0]:.3f} y={top[1]:.3f} top={top[2]:.3f})'
        else:
            result = f'FAIL (objects: {[tuple(round(v, 2) for v in p) for p in pts]})'
    node.destroy_node()
    rclpy.shutdown()
    for p in procs:
        os.killpg(os.getpgid(p.pid), signal.SIGINT)
    time.sleep(2)
    subprocess.run(['pkill', '-f', '[g]z sim'])
    time.sleep(1)
    return result


if __name__ == '__main__':
    names = sys.argv[1:] or [os.path.basename(p)[:-5] for p in sorted(glob.glob(ROOT + '/unified_manip/config/arms/*.yaml'))
                             if 'urdf:' in open(p).read() and not os.path.basename(p).startswith('openarm')]
    for i, n in enumerate(names):
        print(f'{n:18s} {check(n, 100 + i)}', flush=True)
