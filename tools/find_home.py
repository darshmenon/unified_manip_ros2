#!/usr/bin/env python3
"""Search for a good 'ready' joint pose per arm: tool pointing down, tip at a useful height and reach, away from
joint limits, with high manipulability. Prints a YAML home line.

  python3 tools/find_home.py xarm6 kinova_gen3 ...
"""
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from render_arm import ARMS, DESC, link_poses  # noqa: E402


def search(name, n=30000, seed=0):
    arm = yaml.safe_load(open(os.path.join(ARMS, name + '.yaml')))
    root = ET.parse(os.path.join(DESC, arm['urdf'])).getroot()
    lim = {}
    for j in root.findall('joint'):
        if j.get('name') in arm['joints']:
            l = j.find('limit')
            lim[j.get('name')] = (float(l.get('lower', -3.1)), float(l.get('upper', 3.1))) if l is not None and j.get('type') == 'revolute' else (-3.1, 3.1)
    lo = np.array([lim[j][0] for j in arm['joints']])
    hi = np.array([lim[j][1] for j in arm['joints']])
    mid, half = (lo + hi) / 2, (hi - lo) / 2
    tip = arm['tip_link']

    def pose(q):
        """Tool pose relative to the base link, but with axes kept in the WORLD frame (so 'down' and 'height' mean
        gravity even for arms whose base frame is rotated, like the shoulder-mounted OpenArm)."""
        poses = link_poses(root, dict(zip(arm['joints'], q)))
        T = poses[tip].copy()
        T[:3, 3] -= poses[arm['base_link']][:3, 3]
        return T

    def base_frame_quat(q):
        from scipy.spatial.transform import Rotation
        poses = link_poses(root, dict(zip(arm['joints'], q)))
        return Rotation.from_matrix((np.linalg.inv(poses[arm['base_link']]) @ poses[tip])[:3, :3]).as_quat()

    # reach estimate: farthest tip distance over random configs
    rng = np.random.default_rng(seed)
    reach = max(np.linalg.norm(pose(mid + rng.uniform(-1, 1, len(mid)) * half)[:3, 3]) for _ in range(300))
    hanging = pose(np.zeros(len(mid)))[2, 3] < -0.05
    best, best_score = None, -1
    for _ in range(n):
        q = mid + rng.uniform(-0.55, 0.55, len(mid)) * half
        T = pose(q)
        down = -T[2, 2]  # tool z axis pointing down
        if down < 0.97:
            continue
        r = np.linalg.norm(T[:2, 3])
        h = T[2, 3]
        hmin = -0.85 * reach if hanging else 0.15 * reach  # shoulder-mounted arms (OpenArm) work below their base
        if not (0.30 * reach < r < 0.75 * reach and hmin < h < 0.85 * reach):
            continue
        J = np.zeros((6, len(q)))
        for i in range(len(q)):
            dq = q.copy()
            dq[i] += 1e-4
            T2 = pose(dq)
            J[:3, i] = (T2[:3, 3] - T[:3, 3]) / 1e-4
            dR = T2[:3, :3] @ T[:3, :3].T
            J[3:, i] = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / 2e-4
        manip = np.sqrt(max(np.linalg.det(J @ J.T), 0))
        margin = 1 - np.max(np.abs(q - mid) / half)
        score = manip * (0.3 + margin) * (0.5 + down - 0.97) * (1.0 - abs(np.arctan2(T[1, 3], T[0, 3])) / np.pi * 0.9)
        if score > best_score:
            best, best_score = (q, T), score
    return arm, best, base_frame_quat


if __name__ == '__main__':
    for name in sys.argv[1:]:
        arm, best, bq = search(name)
        if best is None:
            print(f'{name}: nothing found')
            continue
        q, T = best
        print(f'{name}: home: [{", ".join(f"{v:.3f}" for v in q)}]   # tip at {np.round(T[:3, 3], 3).tolist()}')
        print(f'{name}: grasp_orientation: [{", ".join(f"{v:.4f}" for v in bq(q))}]   # tool orientation in the base frame')
