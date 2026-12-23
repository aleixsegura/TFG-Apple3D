"""Scan-to-map refinement anchored to RTK-GNSS.

Direct georeferencing leaves centimetre errors between sweeps. Short groups of
sweeps are aligned (GICP) to the map built from the whole pass, and the
resulting corrections are smoothed. The slow component of the translation is
removed, so the absolute position still comes from the RTK receiver.
"""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor

import numpy as np
from numpy.typing import NDArray
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation


def group_corrections(points: NDArray, group: NDArray, centers: NDArray, voxel: float = 0.06, max_dist: float = 0.25,
                      window: int = 30, exclude: int = 2, threads: int = 4) -> tuple[NDArray, NDArray, NDArray]:
    """6-vector (rotation vector, translation) that aligns each group to its neighbours.

    The target of a group is built from the groups up to ``window`` away, leaving
    out itself and the ``exclude`` closest ones: a map that contains the group
    being aligned pulls it towards where it already is.
    Rotations are expressed about ``centers`` (the vehicle position of the group).
    """
    import small_gicp
    origin = points.mean(0)
    n = len(centers)
    cut = np.searchsorted(group, np.arange(n + 1))
    parts = [small_gicp.voxelgrid_sampling(points[cut[i]:cut[i + 1]] - origin, voxel).points()[:, :3]
             if cut[i + 1] > cut[i] else np.empty((0, 3)) for i in range(n)]
    xi, ok, err = np.zeros((n, 6)), np.zeros(n, bool), np.zeros(n)

    def one(i: int) -> None:
        others = [parts[j] for j in range(max(0, i - window), min(n, i + window + 1)) if abs(j - i) > exclude or n <= exclude]
        others = [q for j, q in enumerate(others) if n > exclude or j != i]
        if len(parts[i]) < 500 or not others or sum(map(len, others)) < 2000:
            return
        target, tree = small_gicp.preprocess_points(np.vstack(others), downsampling_resolution=voxel, num_threads=1)
        src, _ = small_gicp.preprocess_points(parts[i], downsampling_resolution=voxel, num_threads=1)
        r = small_gicp.align(target, src, tree, max_correspondence_distance=max_dist, num_threads=1)
        rot, t, c = r.T_target_source[:3, :3], r.T_target_source[:3, 3], centers[i] - origin
        xi[i, :3] = Rotation.from_matrix(rot).as_rotvec()
        xi[i, 3:] = rot @ c + t - c
        err[i] = r.error / max(r.num_inliers, 1)
        ok[i] = r.converged and r.num_inliers > 500 and np.linalg.norm(xi[i, 3:]) < 0.2 and np.linalg.norm(xi[i, :3]) < 0.05

    with ThreadPoolExecutor(threads) as pool:
        list(pool.map(one, range(n)))
    return xi, ok, err


def smooth(xi: NDArray, ok: NDArray, dt: float, fast: float = 0.3, slow: float = 8.0) -> NDArray[np.float64]:
    """Fill rejected groups, low-pass at ``fast`` s and drop translation slower than ``slow`` s."""
    x = np.arange(len(xi))
    f = np.column_stack([np.interp(x, x[ok], xi[ok, k]) for k in range(6)])
    f = gaussian_filter1d(f, fast / dt, axis=0, mode='nearest')
    f[:, 3:] -= gaussian_filter1d(f[:, 3:], slow / dt, axis=0, mode='nearest')
    f[:, :3] -= f[:, :3].mean(0)
    return f


def apply(points: NDArray, t: NDArray, group_t: NDArray, centers: NDArray, xi: NDArray) -> NDArray[np.float64]:
    """Apply the corrections, interpolated at the time of every point."""
    g = lambda v: np.interp(t, group_t, v)
    c = np.column_stack([g(centers[:, k]) for k in range(3)])
    rot = Rotation.from_rotvec(np.column_stack([g(xi[:, k]) for k in range(3)]))
    return rot.apply(points - c) + c + np.column_stack([g(xi[:, k]) for k in range(3, 6)])
