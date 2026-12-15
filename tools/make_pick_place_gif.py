#!/usr/bin/env python3
"""Record a pick and place in headless Gazebo as a GIF: perception finds the red box from the simulated depth camera,
MoveIt plans, the arm moves in Gazebo (gazebo_sync) and carries the box.

  python3 tools/make_pick_place_gif.py franka            -> docs/gifs/franka_pick_place.gif
"""
import os
import signal
import subprocess
import sys
import time

import rclpy
from PIL import Image
from sensor_msgs.msg import Image as Img
from std_msgs.msg import Empty, String

name = sys.argv[1]
root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
out = os.path.join(root, 'docs', 'gifs', f'{name}_pick_place.gif')
os.makedirs(os.path.dirname(out), exist_ok=True)
env = dict(os.environ, ROS_DOMAIN_ID='170', PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION='python')


def start(*cmd, log):
    return subprocess.Popen(cmd, env=env, stdout=open(f'/tmp/claude-1000/{log}.log', 'w'), stderr=subprocess.STDOUT,
                            preexec_fn=os.setsid)


gz = start('ros2', 'launch', 'unified_manip', 'gazebo_camera.launch.py', f'arm:={name}', log=f'gif_gz_{name}')
time.sleep(10)
pp = start('ros2', 'launch', 'unified_manip', 'pick_place.launch.py', f'arm:={name}', 'cloud_topic:=/camera/points',
           log=f'gif_pp_{name}')
os.environ.update(env)
rclpy.init()
node = rclpy.create_node('gif_recorder')
frames, status = [], []


def on_img(m):
    if m.encoding != 'rgb8':
        return
    im = Image.frombytes('RGB', (m.width, m.height), bytes(m.data)).resize((800, 450), Image.LANCZOS)
    frames.append((time.time(), im))


node.create_subscription(Img, '/overview', on_img, 1)
node.create_subscription(String, '/pick_place/status', lambda m: status.append(m.data), 10)
trigger = node.create_publisher(Empty, '/pick_place/pick_first', 1)


def spin(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


try:
    spin(14)                      # stack comes up, perception sees the boxes, a few rest frames are recorded
    t_start = time.time()
    trigger.publish(Empty())
    for _ in range(100):
        spin(0.5)
        if 'DONE' in status or any(s.startswith('FAIL') for s in status):
            break
    spin(2.0)                      # rest frames at the end
    result = 'DONE' if 'DONE' in status else (next((s for s in status if s.startswith('FAIL')), 'timeout'))
finally:
    for p in (pp, gz):
        os.killpg(os.getpgid(p.pid), signal.SIGINT)
    time.sleep(2)
    subprocess.run(['pkill', '-f', '[g]z sim'])
    subprocess.run(['pkill', '-x', 'move_group'])
keep = [im for t, im in frames if t >= t_start - 1.5][::2]          # every other frame: 2x speed
if keep:
    pal = [im.quantize(colors=128, method=Image.Quantize.MEDIANCUT) for im in keep]
    pal[0].save(out, save_all=True, append_images=pal[1:], duration=200, loop=0, optimize=True)
print(f'{name:18s} {result}  {len(keep)} frames  {os.path.getsize(out) / 1e6 if keep else 0:.1f} MB  {out}')
sys.stdout.flush()
os._exit(0)
