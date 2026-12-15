#!/usr/bin/env python3
"""Generate unified_manip_description/robots/jaco2_6dof (Kinova Jaco2 j2n6s300) from kinova-ros.

  AMENT_PREFIX_PATH=<prefix with share/kinova_description> python3 tools/import_jaco2.py <kinova-ros checkout>
"""
import itertools
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

src = os.path.abspath(sys.argv[1]) + '/kinova_description'
dst = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'unified_manip_description', 'robots', 'jaco2_6dof')
os.makedirs(dst + '/meshes', exist_ok=True)
urdf = subprocess.run(['xacro', f'{src}/urdf/j2n6s300_standalone.xacro'], capture_output=True, text=True, check=True).stdout
urdf = re.sub(r'<gazebo.*?</gazebo>', '', urdf, flags=re.S)          # Gazebo-classic plugins are not used here
urdf = re.sub(r'<transmission.*?</transmission>', '', urdf, flags=re.S)
for ref in set(re.findall(r'package://kinova_description/(meshes/[^"]+)', urdf)):
    shutil.copy(f'{src}/{ref}', f'{dst}/meshes/{os.path.basename(ref)}')
urdf = urdf.replace('package://kinova_description/meshes/', 'package://unified_manip_description/robots/jaco2_6dof/meshes/')
open(f'{dst}/jaco2_6dof.urdf', 'w').write(urdf)

root = ET.fromstring(urdf)
joints = [(j.find('parent').get('link'), j.find('child').get('link')) for j in root.iter('joint') if j.find('parent') is not None]
children = {}
for p, c in joints:
    children.setdefault(p, []).append(c)
srdf = ET.Element('robot', name=root.get('name'))
g = ET.SubElement(srdf, 'group', name='manipulator')
ET.SubElement(g, 'chain', base_link='j2n6s300_link_base', tip_link='j2n6s300_end_effector')
s = ET.SubElement(srdf, 'group_state', name='home', group='manipulator')
for i in range(1, 7):
    ET.SubElement(s, 'joint', name=f'j2n6s300_joint_{i}', value='0')
pairs = {tuple(sorted(p)) for p in joints}
stack, sub = ['j2n6s300_link_6'], []          # wrist and hand: fingers touch each other at rest
while stack:
    n = stack.pop()
    sub.append(n)
    stack += children.get(n, [])
pairs |= {tuple(sorted(p)) for p in itertools.combinations(sub, 2)}
for a, b in sorted(pairs):
    ET.SubElement(srdf, 'disable_collisions', link1=a, link2=b, reason='Adjacent')
ET.indent(srdf)
ET.ElementTree(srdf).write(f'{dst}/jaco2_6dof.srdf', xml_declaration=True, encoding='utf-8')
print('wrote', dst)
