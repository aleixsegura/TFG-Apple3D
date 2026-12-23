"""Stage 2 (apple3d): tree segmentation, features and structure."""
import numpy as np
import pytest
from apple3d import features, segment, structure, trees


def test_features_of_a_known_rectangle():
    c, h = np.meshgrid(np.arange(-0.5, 0.5001, 0.01), np.arange(0.0, 2.0001, 0.01))
    f = features.tree_features(c.ravel(), h.ravel())
    assert f['AmpleMax'] == pytest.approx(1) and f['AltMax'] == pytest.approx(2)
    assert f['S_CHULL'] == pytest.approx(2) and f['S_AmpleMax'] == pytest.approx(2)
    assert f['S_Ample90'] == pytest.approx(f['Ample95'] * f['Alt95'])
    assert f['S_reticula005'] == pytest.approx(2, rel=0.1)


def _orchard(rng):
    trees = np.arange(1.0, 9.0, 1.2)
    trunk = np.column_stack((rng.normal(np.repeat(trees, 1500), 0.02), rng.normal(0, 0.02, 1500 * len(trees)),
                             rng.uniform(0, 1, 1500 * len(trees))))
    crown = np.column_stack((rng.normal(np.repeat(trees, 6000), 0.12), rng.normal(0, 0.12, 6000 * len(trees)),
                             rng.uniform(0.7, 2.2, 6000 * len(trees))))
    wire = np.column_stack((rng.uniform(0, 10, 4000), rng.normal(0, 0.005, 4000), rng.normal(2.65, 0.01, 4000)))
    post = np.column_stack((rng.normal(4.0, 0.03, 6000), rng.normal(0, 0.03, 6000), rng.uniform(0, 3.6, 6000)))
    return trees, trunk, crown, wire, post


def test_trellis_is_removed_and_canopy_kept():
    _, trunk, crown, wire, post = _orchard(np.random.default_rng(0))
    p = np.vstack((trunk, crown, wire, post))
    mask = segment.structure_mask(p)
    a, b, c = len(trunk), len(crown), len(wire)
    assert mask[a + b:a + b + c].mean() > 0.95 and mask[a + b + c:].mean() > 0.95
    assert mask[a:a + b].mean() < 0.03


def test_trunks_and_assignment():
    trees, trunk, *_ = _orchard(np.random.default_rng(0))
    found = segment.find_trunks(trunk[:, 0], trunk[:, 1], trunk[:, 2])
    np.testing.assert_allclose(found, trees, atol=0.05)
    assert segment.assign(np.array([-5.0, 1.0, 2.2, 50.0]), trees).tolist() == [0, 1, 2, 0]


def test_skeleton_of_a_fork():
    rng = np.random.default_rng(0)
    u = rng.uniform(0, 1, 4000)
    stem = np.column_stack((0 * u, 0 * u, u))
    arms = [np.column_stack((k * 0.6 * u, 0 * u, 1 + u)) for k in (-1, 1)]
    nodes, edges = structure.skeleton(np.vstack((stem, *arms)) + rng.normal(0, 0.01, (12000, 3)))
    children = np.bincount(edges[:, 1], minlength=len(nodes))
    assert len(edges) == len(nodes) - 1 and (children == 0).sum() == 2


def test_features_file_is_readable_by_compute_metrics(tmp_path):
    import pandas
    rows = [{'id': i, 'e': 1.0, 'n': 2.0, 'features': dict.fromkeys(features.NAMES, 0.5 * i)} for i in (1, 2)]
    trees.write_features(tmp_path / 'f.txt', rows)
    df = pandas.read_csv(tmp_path / 'f.txt', sep=r'\s+')  # same call as python/src/compute_metrics.py
    assert df['S_Ample90'].tolist() == [0.5, 1.0] and len(df) == 2
