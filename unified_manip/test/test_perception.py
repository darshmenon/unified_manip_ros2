import numpy as np

from unified_manip.perception.segmentation import detect


def _box(c, size, n, rng):
    return rng.uniform(np.array(c) - np.array(size) / 2, np.array(c) + np.array(size) / 2, (n, 3))


def test_two_boxes_on_table():
    rng = np.random.default_rng(1)
    table = np.c_[rng.uniform(-0.5, 0.5, 4000), rng.uniform(-0.5, 0.5, 4000), np.zeros(4000)]
    a = _box([0.2, 0.1, 0.03], [0.06, 0.06, 0.06], 800, rng)
    b = _box([-0.15, -0.2, 0.05], [0.05, 0.12, 0.1], 800, rng)
    objs = detect(np.vstack([table, a, b]), crop=[-1, 1, -1, 1, -0.05, 0.5])
    assert len(objs) == 2
    objs.sort(key=lambda o: o.centroid[0])
    assert np.allclose(objs[0].centroid[:2], [-0.15, -0.2], atol=0.02)
    assert np.allclose(objs[1].centroid[:2], [0.2, 0.1], atol=0.02)
    assert abs(objs[0].top - 0.1) < 0.015


def test_empty_cloud():
    assert detect(np.zeros((0, 3))) == []


def test_ignores_things_below_the_table_plane():
    rng = np.random.default_rng(2)
    table = np.c_[rng.uniform(-0.5, 0.5, 4000), rng.uniform(-0.5, 0.5, 4000), np.zeros(4000)]
    edge = np.c_[rng.uniform(-0.5, 0.5, 300), np.full(300, 0.52), rng.uniform(-0.04, -0.005, 300)]  # table side face
    box = _box([0.1, 0.1, 0.04], [0.05, 0.05, 0.08], 600, rng)
    objs = detect(np.vstack([table, edge, box]), crop=[-1, 1, -1, 1, -0.05, 0.5])
    assert len(objs) == 1


def test_ignores_the_arm_base():
    rng = np.random.default_rng(3)
    table = np.c_[rng.uniform(-0.5, 0.5, 4000), rng.uniform(-0.5, 0.5, 4000), np.zeros(4000)]
    base = _box([0.03, 0.0, 0.15], [0.1, 0.1, 0.3], 800, rng)   # the arm's own base column at the origin
    box = _box([0.4, 0.1, 0.04], [0.05, 0.05, 0.08], 600, rng)
    objs = detect(np.vstack([table, base, box]), crop=[-1, 1, -1, 1, -0.05, 0.5], exclude_radius=0.2)
    assert len(objs) == 1 and abs(objs[0].centroid[0] - 0.4) < 0.03


def test_self_filter_removes_the_arm():
    rng = np.random.default_rng(4)
    table = np.c_[rng.uniform(-0.5, 0.5, 4000), rng.uniform(-0.5, 0.5, 4000), np.zeros(4000)]
    link = _box([0.3, -0.2, 0.25], [0.08, 0.08, 0.1], 700, rng)       # an arm link hovering over the table
    box = _box([0.4, 0.2, 0.04], [0.05, 0.05, 0.08], 600, rng)
    cloud = np.vstack([table, link, box])
    assert len(detect(cloud, crop=[-1, 1, -1, 1, -0.05, 0.5])) == 2
    seg = np.array([[0.3, -0.2, 0.25], [0.3, -0.2, 0.2]])             # where the URDF says the link is
    objs = detect(cloud, crop=[-1, 1, -1, 1, -0.05, 0.5], self_points=seg, self_radius=0.1)
    assert len(objs) == 1 and abs(objs[0].centroid[1] - 0.2) < 0.03
