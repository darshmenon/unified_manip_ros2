"""Forward kinematics straight from a URDF (no ROS needed): link poses at a joint configuration."""
import numpy as np


def rpy_to_mat(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def origin(el):
    T = np.eye(4)
    o = el.find('origin') if el is not None else None
    if o is not None:
        T[:3, 3] = [float(v) for v in o.get('xyz', '0 0 0').split()]
        T[:3, :3] = rpy_to_mat([float(v) for v in o.get('rpy', '0 0 0').split()])
    return T


def axis_angle(axis, a):
    axis = np.array(axis, float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    c, s, C = np.cos(a), np.sin(a), 1 - np.cos(a)
    T = np.eye(4)
    T[:3, :3] = [[x * x * C + c, x * y * C - z * s, x * z * C + y * s],
                 [y * x * C + z * s, y * y * C + c, y * z * C - x * s],
                 [z * x * C - y * s, z * y * C + x * s, z * z * C + c]]
    return T


def link_poses(root, q):
    joints = {j.get('name'): j for j in root.findall('joint') if j.find('parent') is not None}
    for name, j in joints.items():  # mimic joints follow their master
        m = j.find('mimic')
        if m is not None and name not in q:
            q[name] = float(m.get('multiplier', 1)) * q.get(m.get('joint'), 0.0) + float(m.get('offset', 0))
    by_parent = {}
    for j in joints.values():
        by_parent.setdefault(j.find('parent').get('link'), []).append(j)
    children = {j.find('child').get('link') for j in joints.values()}
    base = next(l.get('name') for l in root.findall('link') if l.get('name') not in children)
    q = dict(q)
    poses = {base: np.eye(4)}
    stack = [base]
    while stack:
        link = stack.pop()
        for j in by_parent.get(link, []):
            T = poses[link] @ origin(j)
            if j.get('type') in ('revolute', 'continuous'):
                T = T @ axis_angle([float(v) for v in (j.find('axis').get('xyz') if j.find('axis') is not None else '1 0 0').split()], q.get(j.get('name'), 0.0))
            elif j.get('type') == 'prismatic':
                ax = np.array([float(v) for v in j.find('axis').get('xyz').split()])
                P = np.eye(4)
                P[:3, 3] = ax / np.linalg.norm(ax) * q.get(j.get('name'), 0.0)
                T = T @ P
            poses[j.find('child').get('link')] = T
            stack.append(j.find('child').get('link'))
    return poses
