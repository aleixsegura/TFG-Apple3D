"""The eight geometrical characteristics used in the thesis, per tree.

``S_AmpleMax`` and ``S_Ample90`` are products of width and height in the
reference files (AmpleMax*AltMax and Ample95*Alt95), so despite its name
``S_Ample90`` uses the 95th percentile, as the README stated.
"""
from __future__ import annotations

import numpy as np
from numpy.typing import NDArray
from scipy.spatial import ConvexHull

NAMES = ['AmpleMax', 'Ample95', 'AltMax', 'Alt95', 'S_CHULL', 'S_AmpleMax', 'S_Ample90', 'S_reticula005']


def tree_features(c: NDArray, h: NDArray, cell: float = 0.05) -> dict[str, float]:
    """``c``: distance across the row (m); ``h``: height above ground (m)."""
    w, w95 = float(np.ptp(c)), float(2 * np.percentile(np.abs(c - np.median(c)), 95))
    a, a95 = float(h.max()), float(np.percentile(h, 95))
    ij = np.unique(np.column_stack((np.floor(c / cell), np.floor(h / cell))).astype(np.int64), axis=0)
    hull = ConvexHull(np.column_stack((c, h)))
    return dict(zip(NAMES, (w, w95, a, a95, float(hull.volume), w * a, w95 * a95, len(ij) * cell ** 2)))


def compare(truth: NDArray, value: NDArray) -> dict[str, float]:
    e = value - truth
    return {'MAE': float(np.abs(e).mean()), 'MAPE': float((np.abs(e) / np.abs(truth)).mean() * 100),
            'RMSE': float(np.sqrt((e ** 2).mean())), 'R2': float(np.corrcoef(truth, value)[0, 1] ** 2),
            'sesgo': float(e.mean())}
