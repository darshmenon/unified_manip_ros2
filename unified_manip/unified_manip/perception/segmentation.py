"""Arm-agnostic tabletop segmentation on an N x 3 point array in the arm's base frame. numpy + scipy only."""
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree


@dataclass
class DetectedObject:
    centroid: np.ndarray   # x y z of the point centroid
    top: float             # highest z
    size: np.ndarray       # bounding-box extents along x y z
    yaw: float             # rotation of the principal xy axis, radians
    n_points: int


def voxel_downsample(pts, voxel):
    if voxel <= 0 or len(pts) == 0:
        return pts
    keys = np.floor(pts / voxel).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return pts[np.sort(idx)]


def crop_box(pts, box):
    """box = [xmin, xmax, ymin, ymax, zmin, zmax]"""
    lo, hi = np.array(box[0::2]), np.array(box[1::2])
    return pts[np.all((pts >= lo) & (pts <= hi), axis=1)]


def remove_plane(pts, dist=0.01, iters=200, seed=0):
    """RANSAC the dominant plane (the table) and return the points not on it, plus the plane (n, d)."""
    if len(pts) < 50:
        return pts, None
    rng = np.random.default_rng(seed)
    best, best_n = None, 0
    for _ in range(iters):
        p = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(p[1] - p[0], p[2] - p[0])
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        d = -n @ p[0]
        count = int((np.abs(pts @ n + d) < dist).sum())
        if count > best_n:
            best, best_n = (n, d), count
    n, d = best
    return pts[np.abs(pts @ n + d) >= dist], (n, d)


def cluster(pts, tol=0.03, min_points=30):
    if len(pts) == 0:
        return []
    pairs = cKDTree(pts).query_pairs(tol, output_type='ndarray')
    graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(pts), len(pts)))
    _, labels = connected_components(graph, directed=False)
    out = [pts[labels == k] for k in range(labels.max() + 1)]
    return [c for c in out if len(c) >= min_points]


def describe(c):
    xy = c[:, :2] - c[:, :2].mean(axis=0)
    w, v = np.linalg.eigh(np.cov(xy.T)) if len(c) > 2 else (np.ones(2), np.eye(2))
    major = v[:, np.argmax(w)]
    return DetectedObject(centroid=c.mean(axis=0), top=float(c[:, 2].max()), size=c.max(axis=0) - c.min(axis=0),
                          yaw=float(np.arctan2(major[1], major[0])), n_points=len(c))


def detect(pts, crop=None, voxel=0.01, plane_dist=0.01, tol=0.03, min_points=30, remove_table=True, min_height=0.02, exclude_radius=0.0, rest_tol=None, self_points=None, self_radius=0.1):
    pts = pts[np.isfinite(pts).all(axis=1)]
    if crop is not None:
        pts = crop_box(pts, crop)
    if self_points is not None and len(self_points):  # the robot's own links, from its URDF and joint state
        pts = pts[cKDTree(self_points).query(pts)[0] > self_radius]
    if exclude_radius > 0:  # the arm itself stands at the origin of its base frame: never treat it as an object
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) > exclude_radius]
    pts = voxel_downsample(pts, voxel)
    plane = None
    if remove_table:
        pts, plane = remove_plane(pts, plane_dist)
    clusters = cluster(pts, tol, min_points)
    if plane is not None:  # keep only things standing on the table: drop table edges and anything below the plane
        n, d = plane
        if n[2] < 0:
            n, d = -n, -d
        # tall enough and nothing below the plane (table edges). rest_tol is off by default: seen from above, a tall
        # object shows only its top face, so 'lowest point near the table' would reject real objects.
        clusters = [c for c in clusters if (c @ n + d).max() >= min_height and (c @ n + d).min() > -plane_dist * 2
                    and (rest_tol is None or (c @ n + d).min() <= rest_tol)]
    return sorted((describe(c) for c in clusters), key=lambda o: -o.top)
