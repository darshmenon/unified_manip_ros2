#!/usr/bin/env python3
"""Generate unified_manip_description/robots/openarm from the OpenArm xacro: one bimanual URDF, visual meshes decimated
(the originals are 70+ MB), an SRDF with left_arm and right_arm groups.

  AMENT_PREFIX_PATH=<prefix containing share/openarm_description> python3 tools/import_openarm.py ~/openarm_description
"""
import itertools
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import open3d as o3d
import trimesh

src = os.path.abspath(sys.argv[1])
dst = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'unified_manip_description', 'robots', 'openarm')
os.makedirs(dst + '/meshes', exist_ok=True)
urdf = subprocess.run(['xacro', f'{src}/assets/robot/openarm_v1.0/urdf/openarm_v10.urdf.xacro'],
                      capture_output=True, text=True, check=True).stdout
urdf = re.sub(r'<!--.*?-->', '', urdf, flags=re.S)  # upstream comments contain unresolved xacro paths
done = {}


def convert(ref):
    path = ref.replace('package://openarm_description/', src + '/')
    key = re.sub(r'[^A-Za-z0-9]+', '_', ref.replace('package://openarm_description/assets/', ''))
    out = f'{dst}/meshes/{os.path.splitext(key)[0]}'
    if '/collision/' in ref:
        out += '.stl'
        if not os.path.exists(out):
            trimesh.load(path, force='mesh').export(out)
    else:  # visual: decimate, keep it as a single STL (colors come from the URDF)
        out += '.stl'
        if not os.path.exists(out):
            m = trimesh.load(path, force='mesh')
            om = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(m.vertices), o3d.utility.Vector3iVector(m.faces))
            target = min(len(m.faces), 6000)
            om = om.simplify_quadric_decimation(target_number_of_triangles=target)
            trimesh.Trimesh(np.asarray(om.vertices), np.asarray(om.triangles)).export(out)
    return 'package://unified_manip_description/robots/openarm/meshes/' + os.path.basename(out)


for ref in sorted(set(re.findall(r'filename="([^"]+)"', urdf))):
    done[ref] = convert(ref)
for ref, new in done.items():
    urdf = urdf.replace(f'"{ref}"', f'"{new}"')
open(f'{dst}/openarm.urdf', 'w').write(urdf)

# SRDF: two 7-dof groups, adjacent + hand-subtree collisions disabled
root = ET.fromstring(urdf)
joints = [(j.find('parent').get('link'), j.find('child').get('link')) for j in root.iter('joint') if j.find('parent') is not None]
children = {}
for p, c in joints:
    children.setdefault(p, []).append(c)
srdf = ET.Element('robot', name=root.get('name'))
for side in ('left', 'right'):
    g = ET.SubElement(srdf, 'group', name=f'{side}_arm')
    ET.SubElement(g, 'chain', base_link=f'openarm_{side}_link0', tip_link=f'openarm_{side}_hand_tcp')
    s = ET.SubElement(srdf, 'group_state', name='home', group=f'{side}_arm')
    for i in range(1, 8):
        ET.SubElement(s, 'joint', name=f'openarm_{side}_joint{i}', value='0')
pairs = {tuple(sorted(p)) for p in joints}
for side in ('left', 'right'):
    stack, sub = [f'openarm_{side}_link7'], []
    while stack:
        n = stack.pop()
        sub.append(n)
        stack += children.get(n, [])
    pairs |= {tuple(sorted(p)) for p in itertools.combinations(sub, 2)}
for a, b in sorted(pairs):
    ET.SubElement(srdf, 'disable_collisions', link1=a, link2=b, reason='Adjacent')
ET.indent(srdf)
ET.ElementTree(srdf).write(f'{dst}/openarm.srdf', xml_declaration=True, encoding='utf-8')
print('wrote', dst, len(done), 'meshes')
