"""Soft shade of the canopy, on itself and on the ground, marched through a voxel grid."""
from __future__ import annotations

import numpy as np
from numpy.typing import NDArray
from scipy.ndimage import gaussian_filter, map_coordinates

SUN = np.array([-0.45, 0.72, 0.52]) / np.linalg.norm([-0.45, 0.72, 0.52])   # x east, y up, z south; same as the viewer
SKY = np.array([[0, 1, 0]] + [[np.sin(a) * 0.8, 0.6, np.cos(a) * 0.8] for a in np.arange(6) * np.pi / 3])


class Canopy:
    """Occupancy of a cloud in viewer axes."""

    def __init__(self, xyz: NDArray, cell: float = 0.04):
        self.cell, self.lo = cell, xyz.min(0) - 4 * cell
        i = np.floor((xyz - self.lo) / cell).astype(int)
        grid = np.zeros(i.max(0) + 5, np.float32)
        grid[tuple(i.T)] = 1
        self.grid = gaussian_filter(grid, 0.8)

    def through(self, p: NDArray, direction: NDArray, reach: float = 4.5, start: float = 0.07, k: float = 7.0) -> NDArray:
        """Share of light that arrives at ``p`` from ``direction``."""
        total, step = np.zeros(len(p)), 1.5 * self.cell
        for t in np.arange(start, reach, step):
            q = (p + direction * t - self.lo) / self.cell - 0.5
            inside = np.flatnonzero(((q > 0) & (q < np.array(self.grid.shape) - 1)).all(1))
            if len(inside):
                total[inside] += map_coordinates(self.grid, q[inside].T, order=1) * step
        return np.exp(-k * total)

    def sun(self, p: NDArray, **kw) -> NDArray:
        return self.through(p, SUN, **kw)

    def sky(self, p: NDArray, **kw) -> NDArray:
        return np.mean([self.through(p, d / np.linalg.norm(d), **kw) for d in SKY], axis=0)

    def on_itself(self, p: NDArray) -> NDArray:
        """0 to 1 for every point, computed once per voxel."""
        v, inv = np.unique(np.floor((p - self.lo) / self.cell).astype(np.int64), axis=0, return_inverse=True)
        c = (v + 0.5) * self.cell + self.lo
        light = 0.5 * self.sun(c, reach=1.5) + 0.5 * self.sky(c, reach=1.0)
        a, b = np.percentile(light, [3, 97])
        return np.clip((light - a) / (b - a), 0, 1)[inv.ravel()]
