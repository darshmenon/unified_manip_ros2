"""Builds a Gazebo world for any arm: the arm posed at its home pose (static, visual only), a table, two objects
and an overhead RGB-D camera. The world frame is the arm base frame."""
import math
import os
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_directory

from . import registry
from .urdf_fk import link_poses, origin


def _pose(T):
    x, y, z = T[:3, 3]
    R = T[:3, :3]
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    if abs(R[2, 0]) < 0.99999:
        roll, yaw = math.atan2(R[2, 1], R[2, 2]), math.atan2(R[1, 0], R[0, 0])
    else:
        roll, yaw = math.atan2(-R[1, 2], R[1, 1]), 0.0
    return f'{x:.6f} {y:.6f} {z:.6f} {roll:.6f} {pitch:.6f} {yaw:.6f}'


def arm_model_sdf(arm, split=True):
    """Visual-only arm at its home pose. split=True gives one static model per link (arm_<link>) so gazebo_sync can
    move each with set_pose; split=False gives a single static model."""
    paths = registry.description_paths(arm)
    if not paths:
        return ''
    desc = os.path.dirname(os.path.dirname(os.path.dirname(paths[0])))
    root = ET.parse(paths[0]).getroot()
    poses = link_poses(root, dict(zip(arm.joints, arm.home)))
    mats = {m.get('name'): m.find('color').get('rgba') for m in root.findall('material') if m.find('color') is not None}
    out = [] if split else ['<model name="arm"><static>true</static>']
    for link in root.findall('link'):
        visuals = link.findall('visual')
        if not visuals or link.get('name') not in poses:
            continue
        if split:
            out.append(f'<model name="arm_{link.get("name")}"><static>true</static><pose>{_pose(poses[link.get("name")])}</pose><link name="l">')
        else:
            out.append(f'<link name="{link.get("name")}"><pose>{_pose(poses[link.get("name")])}</pose>')
        for i, vis in enumerate(visuals):
            g = vis.find('geometry')
            if g.find('mesh') is not None:
                f = g.find('mesh').get('filename').replace('package://unified_manip_description/', desc + '/')
                if not os.path.isfile(f):
                    continue
                scale = g.find('mesh').get('scale', '1 1 1')
                geo = f'<mesh><uri>file://{f}</uri><scale>{scale}</scale></mesh>'
            elif g.find('box') is not None:
                geo = f'<box><size>{g.find("box").get("size")}</size></box>'
            elif g.find('cylinder') is not None:
                c = g.find('cylinder')
                geo = f'<cylinder><radius>{c.get("radius")}</radius><length>{c.get("length")}</length></cylinder>'
            elif g.find('sphere') is not None:
                geo = f'<sphere><radius>{g.find("sphere").get("radius")}</radius></sphere>'
            else:
                continue
            rgba = None
            m = vis.find('material')
            if m is not None:
                col = m.find('color')
                rgba = col.get('rgba') if col is not None else mats.get(m.get('name'))
            mat = f'<material><diffuse>{rgba}</diffuse><ambient>{rgba}</ambient></material>' if rgba else ''
            out.append(f'<visual name="v{i}"><pose>{_pose(origin(vis))}</pose><geometry>{geo}</geometry>{mat}</visual>')
        out.append('</link></model>' if split else '</link>')
    if not split:
        out.append('</model>')
    return '\n'.join(out)


def arm_height(arm):
    """Highest link frame at the home pose, in metres (sizes the cameras so large arms stay in frame)."""
    paths = registry.description_paths(arm)
    if not paths:
        return 0.8
    poses = link_poses(ET.parse(paths[0]).getroot(), dict(zip(arm.joints, arm.home)))
    return max(float(T[2, 3]) for T in poses.values())


def free_object_y(arm, x):
    """Sideways offset for the objects with the most clearance from the arm, seen from above (the camera looks down,
    so a forearm over the objects would hide them)."""
    paths = registry.description_paths(arm)
    if not paths:
        return 0.0
    poses = link_poses(ET.parse(paths[0]).getroot(), dict(zip(arm.joints, arm.home)))
    root = ET.parse(paths[0]).getroot()
    pts = []
    for j in root.findall('joint'):
        if j.find('parent') is None:
            continue
        a, b = poses.get(j.find('parent').get('link')), poses.get(j.find('child').get('link'))
        if a is None or b is None:
            continue
        for t in np.linspace(0, 1, 8):
            p = a[:3, 3] * (1 - t) + b[:3, 3] * t
            if p[2] > 0.06:  # anything above the objects can occlude them
                pts.append(p[:2])
    if not pts:
        return 0.0
    pts = np.array(pts)
    best, best_score = 0.0, -1.0
    for y in np.arange(-0.35, 0.351, 0.05):
        clearance = min(0.20, float(np.min(np.hypot(pts[:, 0] - x, pts[:, 1] - y))))
        score = clearance - 0.01 * abs(y)  # prefer the middle when clearance is equal
        if score > best_score:
            best, best_score = float(y), score
    return best


def build_world(arm_name=''):
    """Returns (sdf text, info). arm_name '' gives the scene without an arm; info has object_x and camera_z."""
    share = get_package_share_directory('unified_manip')
    text = open(os.path.join(share, 'worlds', 'tabletop_camera.sdf')).read()
    arm = registry.load_arm(arm_name) if arm_name else None
    x = arm.object_x if arm else 0.45
    y = free_object_y(arm, x) if arm else 0.0
    scale = max(1.0, arm_height(arm) / 1.0) if arm else 1.0
    tx = x * 0.55
    cx, cy = tx + (x + 1.05 - tx) * scale, -1.3 * scale
    yaw = math.atan2(0.0 - cy, tx - cx)
    cam_z = max(1.0, (arm_height(arm) + 0.3) if arm else 1.0)
    rep = {'@OBJ_Y@': f'{y:.3f}', '@CYL_Y@': f'{y - 0.25:.3f}', '@CAM_Z@': f'{cam_z:.3f}', '@OV_Z@': f'{1.3 * scale:.3f}', '@FAR@': f'{cam_z + 1.5:.2f}','@TABLE_X@': x, '@TABLE_L@': 2 * x + 0.3, '@OBJ_X@': x, '@CYL_X@': x - 0.15,
           '@CAM_X@': cx, '@CAM_Y@': cy, '@CAM_YAW@': f'{yaw:.4f}'}
    for k, v in rep.items():
        text = text.replace(k, str(v))
    return text.replace('@ARM@', arm_model_sdf(arm) if arm else ''), {'object_x': x, 'object_y': y, 'camera_z': cam_z}


def write_world(arm_name=''):
    text, info = build_world(arm_name)
    f = tempfile.NamedTemporaryFile('w', suffix='.sdf', prefix=f'unified_manip_{arm_name or "scene"}_', delete=False)
    f.write(text)
    f.close()
    return f.name, info
