#!/usr/bin/env python3
"""Headless Gazebo pictures: each arm posed on the table with the overhead camera and objects.
Starts Gazebo and the bridge per arm, saves the 1920x1080 overview to docs/images/gazebo/<arm>.png.

  python3 tools/gazebo_arm_images.py [arm ...]       (no args = every arm with a URDF)
"""
import glob
import os
import signal
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, 'docs', 'images', 'gazebo')
names = sys.argv[1:] or [os.path.basename(p)[:-5] for p in sorted(glob.glob(ROOT + '/unified_manip/config/arms/*.yaml'))
                         if 'urdf:' in open(p).read() and not os.path.basename(p).startswith('openarm')]  # OpenArm hangs from a column: not placed on the table yet
os.makedirs(OUT, exist_ok=True)
for i, n in enumerate(names):
    env = dict(os.environ, ROS_DOMAIN_ID=str(140 + i))
    p = subprocess.Popen(['ros2', 'launch', 'unified_manip', 'gazebo_camera.launch.py', f'arm:={n}'], env=env,
                         stdout=open(f'/tmp/claude-1000/gz_{n}.log', 'w'), stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    time.sleep(14)
    r = subprocess.run([sys.executable, os.path.join(ROOT, 'tools', 'save_camera_image.py'), '/overview', f'{OUT}/{n}.png'],
                       env=env, capture_output=True, text=True)
    print(f'{n:18s}', (r.stdout or r.stderr).strip()[:80], flush=True)
    os.killpg(os.getpgid(p.pid), signal.SIGINT)
    time.sleep(2)
    subprocess.run(['pkill', '-f', '[g]z sim'])
    time.sleep(1)
