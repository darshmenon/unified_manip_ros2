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
