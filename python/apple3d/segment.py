"""From a georeferenced cloud to individual trees of one row."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray
from scipy.ndimage import gaussian_filter1d, label, uniform_filter
from scipy.signal import find_peaks


@dataclass
class RowFrame:
    """Row axes: ``s`` along the row, ``c`` across it (left positive)."""
    origin: NDArray[np.float64]
    direction: NDArray[np.float64]

    @property
    def left(self) -> NDArray[np.float64]:
        return np.array([-self.direction[1], self.direction[0]])

    def to_row(self, xy: NDArray) -> NDArray[np.float64]:
        d = np.asarray(xy, np.float64)[:, :2] - self.origin
        return np.column_stack((d @ self.direction, d @ self.left))

    def to_world(self, sc: NDArray) -> NDArray[np.float64]:
        sc = np.atleast_2d(sc)
        return self.origin + sc[:, :1] * self.direction + sc[:, 1:2] * self.left


def height_above_ground(s: NDArray, z: NDArray, step: float = 0.5, pct: float = 3) -> NDArray[np.float64]:
    """Height over a ground profile taken along the row (the strip must be narrow)."""
    order = np.argsort(s)
    ss, zz = s[order], z[order]
    x = np.arange(ss[0], ss[-1] + step, step)
    lo, hi = np.searchsorted(ss, x - step), np.searchsorted(ss, x + step)
    g = np.array([np.percentile(zz[i:j], pct) if j - i > 100 else np.nan for i, j in zip(lo, hi)])
    ok = np.isfinite(g)
    return z - np.interp(s, x[ok], g[ok])


def drop_sparse(p: NDArray, voxel: float = 0.05, min_neighbours: int = 10) -> NDArray[np.bool_]:
    """Mask that removes isolated points and trellis wires.

    A wire crosses about 5 cells of the 5x5x5 neighbourhood of a voxel; foliage
    and branches fill many more.
    """
    i = np.floor((p - p.min(0)) / voxel).astype(np.int64)
    grid = np.zeros(i.max(0) + 1, np.float32)
    grid[tuple(i.T)] = 1
    n = uniform_filter(grid, 5, mode='constant') * 125
    return n[tuple(i.T)] >= min_neighbours - 0.5


def voxel_unique(p: NDArray, voxel: float = 0.02) -> NDArray[np.int64]:
    """Index of one point per occupied voxel (evens out the density)."""
    i = np.floor((p - p.min(0)) / voxel).astype(np.int64)
    n = i.max(0) + 1
    return np.unique((i[:, 0] * n[1] + i[:, 1]) * n[2] + i[:, 2], return_index=True)[1]


def find_trunks(s: NDArray, c: NDArray, h: NDArray, spacing: float = 1.2, half_width: float = 0.35) -> NDArray[np.float64]:
    """Trunk positions along the row from the density just above the ground."""
    m = (np.abs(c) < half_width) & (h > 0.18) & (h < 0.42)
    edges = np.arange(s.min() - spacing, s.max() + spacing, 0.025)  # margin: end trees have a neighbour on one side only
    d = np.histogram(s[m], edges)[0].astype(float)
    d = gaussian_filter1d(np.minimum(d, np.percentile(d, 98)), 3)
    d /= gaussian_filter1d(d, spacing / 0.025) + 0.05 * d.mean() + 1e-9
    pk = find_peaks(d, height=1.5, distance=int(0.5 * spacing / 0.025))[0]
    return edges[pk] + 0.0125


def assign(s: NDArray, trees: NDArray) -> NDArray[np.int64]:
    """1-based tree id by the midpoint between consecutive trees; 0 outside the row."""
    trees = np.asarray(trees)
    gap = np.diff(trees)
    cuts = np.r_[trees[0] - min(gap[0], 1.3) / 2, (trees[1:] + trees[:-1]) / 2, trees[-1] + min(gap[-1], 1.3) / 2]
    k = np.searchsorted(cuts, s)
    return np.where(k > len(trees), 0, k)


def find_posts(p: NDArray, above: float = 2.95, max_width: float = 0.3, min_len: float = 0.35) -> NDArray[np.float64]:
    """Trellis posts: narrow, continuous columns that stick out above the canopy. Returns (s, c) of each one."""
    top = p[p[:, 2] > above]
    if len(top) == 0:
        return np.empty((0, 2))
    d = np.histogram(top[:, 0], np.arange(p[:, 0].min(), p[:, 0].max() + 0.1, 0.05))[0]
    pk = find_peaks(gaussian_filter1d(d.astype(float), 1.5), height=3, distance=12)[0]
    out = []
    for x in p[:, 0].min() + 0.05 * pk + 0.025:
        q = top[np.abs(top[:, 0] - x) < 0.35]
        lo, hi = np.percentile(q[:, :2], [5, 95], axis=0)
        filled = len(np.unique(np.floor(q[:, 2] / 0.05))) * 0.05
        if (hi - lo < max_width).all() and filled > min_len:
            out.append(np.median(q[:, :2], axis=0))
    return np.array(out).reshape(-1, 2)


def structure_mask(p: NDArray, wire_levels: tuple[float, ...] | None = None) -> NDArray[np.bool_]:
    """True for points of the trellis (posts and wires), using only their shape.

    Wire heights are the levels covered along almost the whole row. Each wire is
    tracked along the row and its points are removed only where there is no
    foliage immediately above and below, so canopy crossing a wire is kept.
    """
    s, c, h = p.T
    mask = np.zeros(len(p), bool)
    for x, y in find_posts(p):
        mask |= (np.abs(s - x) < 0.14) & (np.abs(c - y) < 0.14) & (h > 2.2)
        mask |= (np.abs(s - x) < 0.10) & (np.abs(c - y) < 0.10)

    slot = np.floor((s - s.min()) / 0.1).astype(int)
    n = slot.max() + 1
    levels = np.arange(1.0, 3.0, 0.03)
    if wire_levels is None:
        cover = np.array([len(np.unique(slot[np.abs(h - l) < 0.03])) / n for l in levels])
        base = np.array([np.percentile(cover[max(0, i - 7):i + 8], 20) for i in range(len(cover))])
        pk = find_peaks(cover - base, height=0.06, distance=8)[0]
        wire_levels = tuple(levels[pk])
    for level in wire_levels:
        near = np.flatnonzero((np.abs(h - level) < 0.16) & ~mask)
        near = near[np.argsort(slot[near], kind='stable')]
        cut = np.searchsorted(slot[near], np.arange(n + 1))
        track = np.full((n, 2), np.nan)
        for i in range(n):
            q = near[cut[i]:cut[i + 1]]
            # Slices where only the wire is present: few points and a thin vertical extent.
            if 3 <= len(q) and np.ptp(np.percentile(h[q], [10, 90])) < 0.06:
                track[i] = np.median(h[q]), np.median(c[q])
        ok = np.isfinite(track[:, 0])
        if ok.sum() < 5:
            continue
        x = np.arange(n)
        t = np.column_stack([gaussian_filter1d(np.interp(x, x[ok], track[ok, k]), 5) for k in (0, 1)])
        dh, dc = h[near] - t[slot[near], 0], np.abs(c[near] - t[slot[near], 1])
        foliage = np.bincount(slot[near][(np.abs(dh) > 0.05) & (np.abs(dh) < 0.13)], minlength=n)
        mask[near[(np.abs(dh) < 0.06) & (dc < 0.10) & (foliage[slot[near]] < 25)]] = True
    return mask


def stake_mask(p: NDArray, width: float = 0.19, min_length: float = 0.25, above: float = 1.2, layer: float = 0.05) -> NDArray[np.bool_]:
    """True for the bare part of the training stakes: thin vertical columns with no foliage around.

    Each 5 cm layer is split into connected patches seen from above. A patch
    narrower than ``width`` in both directions that repeats at the same place for
    ``min_length`` is a stake. Lower layers are skipped: trunks look the same.
    """
    mask = np.zeros(len(p), bool)
    high = np.flatnonzero(p[:, 2] > above)
    if not len(high):
        return mask
    cell = 0.03
    q = p[high]
    z = np.floor((q[:, 2] - above) / layer).astype(int)
    i, j = (np.floor((q[:, k] - q[:, k].min()) / cell).astype(int) for k in (0, 1))
    open_tracks: list[list] = []  # [centre, last layer, point indices per layer]
    done: list[list] = []
    order = np.argsort(z, kind='stable')
    cuts = np.searchsorted(z[order], np.arange(z.max() + 2))
    for lay in range(z.max() + 1):
        m = order[cuts[lay]:cuts[lay + 1]]
        if not len(m):
            continue
        grid = np.zeros((i.max() + 1, j.max() + 1), bool)
        grid[i[m], j[m]] = True
        lab = label(grid, np.ones((3, 3)))[0][i[m], j[m]]
        by = np.argsort(lab, kind='stable')
        for g in np.split(m[by], np.flatnonzero(np.diff(lab[by])) + 1):
            if len(g) < 3 or np.ptp(np.percentile(q[g, 0], [5, 95])) > width or np.ptp(np.percentile(q[g, 1], [5, 95])) > width:
                continue
            c = np.median(q[g, :2], axis=0)
            near = [t for t in open_tracks if lay - 2 <= t[1] < lay and np.hypot(*(t[0] - c)) < 0.07]
            if near:
                t = min(near, key=lambda t: np.hypot(*(t[0] - c)))
                t[0], t[1] = c, lay
                t[2].append(g)
            else:
                open_tracks.append([c, lay, [g]])
        done += [t for t in open_tracks if t[1] < lay - 2]
        open_tracks = [t for t in open_tracks if t[1] >= lay - 2]
    for t in done + open_tracks:
        if len(t[2]) * layer >= min_length:
            mask[high[np.concatenate(t[2])]] = True
            # Tip: where the stake meets the top wire the patch is wider and the column is cut short.
            end = np.flatnonzero((np.hypot(*(q[:, :2] - t[0]).T) < 0.2) & (z > t[1]))
            if len(end) and z[end].max() - t[1] <= round(0.25 / layer):
                mask[high[end]] = True
    return mask


def row_mask(p: NDArray, low: float = 0.35, cell: float = 0.1, min_points: int = 1500) -> NDArray[np.bool_]:
    """True for points of the trees; False for grass, soil and loose clumps.

    Near the ground only trunks are kept: columns that go on upwards just above
    ``low``. Then every piece that is not joined to a sizeable one is dropped.
    """
    i = np.floor((p - p.min(0)) / cell).astype(np.int64)
    band = np.zeros(i[:, :2].max(0) + 1, bool)
    k = (p[:, 2] > low - 0.05) & (p[:, 2] < low + 0.1)
    band[i[k, 0], i[k, 1]] = True
    keep = (p[:, 2] > low) | band[i[:, 0], i[:, 1]]
    grid = np.zeros(i.max(0) + 1, bool)
    grid[tuple(i[keep].T)] = True
    piece = label(grid, np.ones((3, 3, 3)))[0][tuple(i.T)]
    size = np.bincount(piece[keep], minlength=piece.max() + 1)
    return keep & (size[piece] >= min_points)
