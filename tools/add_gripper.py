#!/usr/bin/env python3
"""Fit a real Robotiq 2F-85 (from your UR3_ROS2_PICK_AND_PLACE repo) onto arms with a bare flange.

  python3 tools/add_gripper.py --import-from ~/UR3_ROS2_PICK_AND_PLACE   # once: build the shared fragment + meshes
  python3 tools/add_gripper.py ur3 ur5e xarm6 ...                         # attach to each arm's URDF, SRDF and yaml

The fragment lives in unified_manip_description/grippers/robotiq_2f_85 (meshes are shared by every arm).
Driver joint gripper_finger_joint: 0.0 = open (86 mm), 0.30 = 57 mm, closes on the 6 cm demo box. Pad centre is 0.15 m
beyond the tool frame (tcp_offset).
"""
import argparse
import os
import re
import shutil
import subprocess
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DESC = os.path.join(ROOT, 'unified_manip_description')
SHARED = os.path.join(DESC, 'grippers', 'robotiq_2f_85')
ARMS = os.path.join(ROOT, 'unified_manip', 'config', 'arms')
MESH_URI = 'package://unified_manip_description/grippers/robotiq_2f_85/meshes/'
GRIPPER_YAML = """gripper:
  plugin: joint_position
  topic: /gripper_controller/commands
  joints: [gripper_finger_joint]
  open: [0.0]
  closed: [0.3]
  tcp_offset: 0.15
"""


def import_fragment(src):
    wrapper = '/tmp/claude-1000/wrap_2f85.xacro'
    open(wrapper, 'w').write(
        '<?xml version="1.0"?><robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="wrap">'
        '<xacro:include filename="$(find robotiq_2f_85_gripper_visualization)/urdf/robotiq_arg2f_85_model_macro.xacro"/>'
        '<xacro:robotiq_arg2f_85 prefix="gripper_"/></robot>')
    out = subprocess.run(['xacro', wrapper], capture_output=True, text=True, check=True).stdout
    body = out[out.index('<link'):out.rindex('</robot>')]
    body = re.sub(r'<gazebo.*?</gazebo>', '', body, flags=re.S)
    mesh_src = os.path.join(src, 'robotiq_2f_85_gripper_visualization', 'meshes')
    shutil.copytree(mesh_src, SHARED + '/meshes', dirs_exist_ok=True)
    body = body.replace('package://robotiq_2f_85_gripper_visualization/meshes/', MESH_URI)
    open(SHARED + '/robotiq_2f_85.fragment.xml', 'w').write(body)
    print('fragment written', len(body), 'bytes')


def attach(name):
    path = os.path.join(ARMS, name + '.yaml')
    cfg = yaml.safe_load(open(path))
    urdf_path = os.path.join(DESC, cfg['urdf'])
    urdf = open(urdf_path).read()
    if 'gripper_robotiq_arg2f_base_link' in urdf:
        return 'already has the gripper'
    frag = open(SHARED + '/robotiq_2f_85.fragment.xml').read()
    mount = (f'<joint name="gripper_mount" type="fixed"><parent link="{cfg["tip_link"]}"/>'
             '<child link="gripper_robotiq_arg2f_base_link"/><origin xyz="0 0 0.01" rpy="0 0 0"/></joint>')
    open(urdf_path, 'w').write(urdf.replace('</robot>', frag + '\n' + mount + '\n</robot>'))
    subprocess.run([sys.executable, os.path.join(ROOT, 'tools', 'add_acm.py'), urdf_path, os.path.join(DESC, cfg['srdf'])], check=True)
    text = open(path).read()
    if 'gripper:' not in text:
        open(path, 'w').write(text.rstrip('\n') + '\n' + GRIPPER_YAML)
    return 'ok'


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--import-from')
    ap.add_argument('arms', nargs='*')
    a = ap.parse_args()
    if a.import_from:
        import_fragment(os.path.expanduser(a.import_from))
    for n in a.arms:
        print(f'{n:16s}', attach(n))
