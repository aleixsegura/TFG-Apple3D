"""Experimental per-tree structure: canopy volume and a geodesic skeleton."""
from __future__ import annotations

import numpy as np
from numpy.typing import NDArray
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.spatial import cKDTree


def canopy_volume(p: NDArray, voxel: float = 0.1, h_min: float = 0.4) -> float:
    """Occupied volume (m3) in 10 cm voxels, above the trunk."""
    q = p[p[:, 2] > h_min]
    return len(np.unique(np.floor(q / voxel).astype(np.int64), axis=0)) * voxel ** 3


def skeleton(p: NDArray, voxel: float = 0.04, link: float = 0.10, level: float = 0.12, min_points: int = 4,
             ) -> tuple[NDArray[np.float64], NDArray[np.int64]]:
    """Branch skeleton from shortest paths to the base of the trunk.

    Points at a similar path length from the base that are connected to each
    other form a node; each node hangs from the node that precedes it on the
    path. With foliage it follows the visible volume, not the wood.
    Returns nodes (x, y, z, radius) and edges (child, parent).
    """
    key = np.floor(p / voxel).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    n = np.bincount(inv.ravel())
    v = np.column_stack([np.bincount(inv.ravel(), p[:, i]) / n for i in range(3)])
    pairs = cKDTree(v).query_pairs(link, output_type='ndarray')
    if len(pairs) == 0:
        return np.empty((0, 4)), np.empty((0, 2), int)
    w = np.linalg.norm(v[pairs[:, 0]] - v[pairs[:, 1]], axis=1) ** 1.5  # favours following branches
    graph = coo_matrix((w, pairs.T), shape=(len(v), len(v))).tocsr()
    low = v[:, 2] < v[:, 2].min() + 0.35
    root = np.flatnonzero(low)[np.argmin(np.linalg.norm(v[low, :2] - np.median(v[low, :2], axis=0), axis=1))]
    dist, pred = dijkstra(graph, directed=False, indices=root, return_predecessors=True)
    ok = np.isfinite(dist)
    order = np.argsort(dist)
    length = np.zeros(len(v))
    for i in order[ok[order]]:
        if pred[i] >= 0:
            length[i] = length[pred[i]] + np.linalg.norm(v[i] - v[pred[i]])
    lev = np.where(ok, (length / level).astype(int), -1)
    same = (lev[pairs[:, 0]] == lev[pairs[:, 1]]) & (lev[pairs[:, 0]] >= 0)
    q = pairs[same]
    _, node = connected_components(coo_matrix((np.ones(len(q)), q.T), shape=(len(v), len(v))), directed=False)
    size = np.bincount(node)
    keep = (size >= min_points) & (np.bincount(node, ok) > 0)
    new = np.cumsum(keep) - 1
    c = np.column_stack([np.bincount(node, v[:, i]) / size for i in range(3)])
    r = np.sqrt(np.bincount(node, ((v - c[node]) ** 2).sum(1)) / size)
    edges = set()
    for i in np.flatnonzero(ok & keep[node]):
        j = pred[i]
        while j >= 0 and (node[j] == node[i] or not keep[node[j]]):
            j = pred[j]
        if j >= 0:
            edges.add((new[node[i]], new[node[j]]))
    first: dict[int, int] = {}
    for a, b in sorted(edges):
        first.setdefault(a, b)
    return np.column_stack((c, r))[keep], np.array(sorted(first.items()), int).reshape(-1, 2)
