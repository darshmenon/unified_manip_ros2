#!/usr/bin/env python3
"""Headless HD render of an arm's URDF at its home pose (EGL, no display needed).

  python3 tools/render_arm.py ur5e [franka ...]      (no args = every arm with a URDF)   -> docs/images/<arm>.png
"""
import glob
import os
import sys
import xml.etree.ElementTree as ET

os.environ.setdefault('PYOPENGL_PLATFORM', 'egl')
import numpy as np  # noqa: E402
import pyrender  # noqa: E402
import trimesh  # noqa: E402
import yaml  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DESC = os.path.join(ROOT, 'unified_manip_description')
ARMS = os.path.join(ROOT, 'unified_manip', 'config', 'arms')
OUT = os.path.join(ROOT, 'docs', 'images')
W, H = 1920, 1080


sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'unified_manip'))
from unified_manip.urdf_fk import axis_angle, link_poses, origin, rpy_to_mat  # noqa: E402,F401


def build(urdf_path, q):
    root = ET.parse(urdf_path).getroot()
    mats = {m.get('name'): [float(v) for v in m.find('color').get('rgba').split()]
            for m in root.findall('material') if m.find('color') is not None}
    poses = link_poses(root, q)
    meshes = []
    for link in root.findall('link'):
        for vis in link.findall('visual'):
            g = vis.find('geometry')
            T = poses.get(link.get('name'), np.eye(4)) @ origin(vis)
            m = None
            if g.find('mesh') is not None:
                f = g.find('mesh').get('filename').replace('package://unified_manip_description/', DESC + '/')
                if not os.path.isfile(f):
                    continue
                m = trimesh.load(f, force='scene')  # keeps the vendor's embedded colors and textures
                sc = g.find('mesh').get('scale')
                if sc:
                    m.apply_scale([float(v) for v in sc.split()])
            elif g.find('box') is not None:
                m = trimesh.creation.box([float(v) for v in g.find('box').get('size').split()])
            elif g.find('cylinder') is not None:
                c = g.find('cylinder')
                m = trimesh.creation.cylinder(float(c.get('radius')), float(c.get('length')))
            elif g.find('sphere') is not None:
                m = trimesh.creation.icosphere(radius=float(g.find('sphere').get('radius')))
            if m is None:
                continue
            m = m.copy() if hasattr(m, 'copy') else m
            m.apply_transform(T)
            mat = vis.find('material')
            rgba = None
            if mat is not None:
                col = mat.find('color')
                rgba = [float(v) for v in col.get('rgba').split()] if col is not None else mats.get(mat.get('name'))
            parts = list(m.dump()) if isinstance(m, trimesh.Scene) else [m]
            for part in parts:
                native = part.visual.kind in ('face', 'vertex', 'texture') and not _is_default_color(part)
                meshes.append((part, None if native else rgba))
    return meshes


def _is_default_color(mesh):
    """trimesh gives uncolored meshes a flat default color; treat that as 'no skin'."""
    try:
        if mesh.visual.kind == 'texture':
            return False
        c = np.asarray(mesh.visual.face_colors if mesh.visual.kind == 'face' else mesh.visual.vertex_colors)
        return len(np.unique(c, axis=0)) == 1 and tuple(c[0][:3]) == (102, 102, 102)
    except Exception:
        return False


def look_at(eye, target, up=(0, 0, 1)):
    f = np.array(target, float) - eye
    f /= np.linalg.norm(f)
    s = np.cross(f, up)
    s /= np.linalg.norm(s)
    u = np.cross(s, f)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = s, u, -f, eye
    return T


def render(name):
    arm = yaml.safe_load(open(os.path.join(ARMS, name + '.yaml')))
    if not arm.get('urdf'):
        return 'SKIP (no URDF)'
    q = dict(zip(arm['joints'], arm['home']))
    meshes = build(os.path.join(DESC, arm['urdf']), q)
    palette = [0.78, 0.8, 0.84, 1.0]
    scene = pyrender.Scene(bg_color=[0.09, 0.11, 0.15, 1.0], ambient_light=[0.22, 0.22, 0.25])
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for m, rgba in meshes:
        lo, hi = np.minimum(lo, m.bounds[0]), np.maximum(hi, m.bounds[1])
        if rgba is None:  # the mesh carries its own skin
            scene.add(pyrender.Mesh.from_trimesh(m, smooth=False))
            continue
        col = rgba if rgba[3] > 0.05 else palette
        scene.add(pyrender.Mesh.from_trimesh(m, material=pyrender.MetallicRoughnessMaterial(
            baseColorFactor=list(col[:3]) + [1.0], metallicFactor=0.2, roughnessFactor=0.55), smooth=False))
    center = (lo + hi) / 2
    size = float(np.linalg.norm(hi - lo))
    floor = trimesh.creation.box([size * 2.2, size * 2.2, 0.004])
    floor.apply_translation([center[0], center[1], lo[2] - 0.002])
    scene.add(pyrender.Mesh.from_trimesh(floor, material=pyrender.MetallicRoughnessMaterial(
        baseColorFactor=[0.16, 0.19, 0.25, 1.0], metallicFactor=0.0, roughnessFactor=0.95)))
    direction = np.array([0.85, -0.75, 0.30])
    eye = center + direction / np.linalg.norm(direction) * size * 1.6
    cam = pyrender.PerspectiveCamera(yfov=np.deg2rad(34), aspectRatio=W / H)
    scene.add(cam, pose=look_at(eye, center))
    for pos, inten in (([1.5, -1.5, 3.0], 2.4), ([-2.0, 1.0, 1.5], 1.2), ([0.0, 2.0, 0.6], 0.8)):
        scene.add(pyrender.DirectionalLight(color=np.ones(3), intensity=inten),
                  pose=look_at(np.array(pos) * size, center))
    r = pyrender.OffscreenRenderer(W, H)
    color, _ = r.render(scene, flags=pyrender.RenderFlags.NONE)
    r.delete()
    os.makedirs(OUT, exist_ok=True)
    out = os.path.join(OUT, name + '.png')
    from PIL import Image
    Image.fromarray(color).save(out, optimize=True)
    return f'OK {out} ({len(meshes)} meshes, {W}x{H})'


if __name__ == '__main__':
    names = sys.argv[1:] or [os.path.basename(p)[:-5] for p in sorted(glob.glob(ARMS + '/*.yaml'))]
    for n in names:
        print(f'{n:18s} {render(n)}', flush=True)
