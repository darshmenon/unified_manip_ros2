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


def detect(pts, crop=None, voxel=0.01, plane_dist=0.01, tol=0.03, min_points=30, remove_table=True):
    pts = pts[np.isfinite(pts).all(axis=1)]
    if crop is not None:
        pts = crop_box(pts, crop)
    pts = voxel_downsample(pts, voxel)
    if remove_table:
        pts, _ = remove_plane(pts, plane_dist)
    return sorted((describe(c) for c in cluster(pts, tol, min_points)), key=lambda o: -o.top)
