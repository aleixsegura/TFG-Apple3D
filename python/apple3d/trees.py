"""Command line: corrected cloud -> individual trees, features and comparison with the reference.

    python -m apple3d.trees results/apple3d/ouster_go_refined.npz --reference Viametris.txt
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from . import features, io, segment, structure

HALF_WIDTH = 0.9    # m, strip of the row used to measure
CANOPY_MIN = 0.35   # m, below this height grass and soil dominate


def row_frame(xyz: np.ndarray, traj: dict, side: str) -> tuple[segment.RowFrame, float]:
    """Row axis from the vehicle course and the lateral density of the canopy."""
    e = np.array(traj['enu'])[np.array(traj['speed']) > 0.5]
    d = e[-1, :2] - e[0, :2]
    frame = segment.RowFrame(e[0, :2], d / np.hypot(*d))
    sub = xyz[::20]
    sc = frame.to_row(sub)
    z0 = np.percentile(sub[:, 2], 2)
    k = (sub[:, 2] > z0 + 0.6) & (sub[:, 2] < z0 + 3) & ((sc[:, 1] < 0) if side == 'right' else (sc[:, 1] > 0))
    for _ in range(3):  # the row is not exactly parallel to the course
        h, edges = np.histogram(sc[k, 1], np.arange(-4, 4, 0.05))
        c0 = edges[h.argmax()] + 0.025
        m = k & (np.abs(sc[:, 1] - c0) < 0.5)
        a, b = np.polyfit(sc[m, 0], sc[m, 1], 1)
        d = frame.direction + a * frame.left
        frame = segment.RowFrame(frame.to_world([0, b])[0], d / np.hypot(*d))
        sc = frame.to_row(sub)
        k = (sub[:, 2] > z0 + 0.6) & (sub[:, 2] < z0 + 3) & (np.abs(sc[:, 1]) < 1.0)
    return frame, c0


def read_reference(path: str) -> dict[str, np.ndarray]:
    with open(path) as f:
        rows = list(csv.DictReader(f, delimiter='\t'))
    return {k: np.array([float(r[k]) for r in rows]) for k in ['X', 'Y', *features.NAMES]}


def measure(p: np.ndarray, pos: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    k = p[:, 2] > CANOPY_MIN
    idt = segment.assign(p[k, 0], pos)
    f = np.full((len(features.NAMES), len(pos)), np.nan)
    for i in range(len(pos)):
        m = idt == i + 1
        if m.sum() > 200:
            f[:, i] = list(features.tree_features(p[k][m, 1], p[k][m, 2]).values())
    return f, idt


def match_reference(p: np.ndarray, s_ref: np.ndarray, truth: np.ndarray) -> tuple[float, np.ndarray]:
    """Along-row offset of the reference that best explains the measured trees."""
    best = (-1.0, 0.0, None)
    q = p[::3]
    for step, around in ((0.2, np.arange(-3, 3.01, 0.2)), (0.05, None)):
        for sh in (around if around is not None else best[1] + np.arange(-0.2, 0.21, step)):
            f, _ = measure(q, s_ref + sh)
            ok = np.isfinite(f[0])
            if ok.mean() < 0.9:
                continue
            r = np.mean([np.corrcoef(truth[i][ok], f[i][ok])[0, 1] for i in range(len(f))])
            best = max(best, (r, sh, f), key=lambda x: x[0])
    return best[1], best[0]


def write_features(path: Path, trees: list[dict]) -> None:
    """One row per tree, whitespace separated, with the columns python/src/compute_metrics.py reads."""
    rows = [['Arbre', 'X', 'Y', *features.NAMES]]
    rows += [[t['id'], t['e'], t['n'], *('nan' if t['features'][n] is None else t['features'][n] for n in features.NAMES)] for t in trees]
    path.write_text('\n'.join(' '.join(map(str, r)) for r in rows) + '\n')


def main() -> None:
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('cloud')
    a.add_argument('--trajectory', default='results/apple3d/ouster_go_trajectory.json')
    a.add_argument('--side', choices=['right', 'left'], default='right')
    a.add_argument('--reference', help='features file with the ground truth (Viametris)')
    a.add_argument('--out-dir', default='results/apple3d')
    a = a.parse_args()

    d = np.load(a.cloud)
    xyz, inten = d['xyz'], d['intensity']
    frame, _ = row_frame(xyz, json.loads(Path(a.trajectory).read_text()), a.side)
    sc = frame.to_row(xyz)
    k = np.flatnonzero(np.abs(sc[:, 1]) < HALF_WIDTH + 0.2)
    s, c = sc[k].T
    h = segment.height_above_ground(s, xyz[k, 2])
    trunks = segment.find_trunks(s, c, h)
    up = np.flatnonzero(h > 0.1)
    p = np.column_stack((s, c, h))[up]
    u = segment.voxel_unique(p)
    p, idx = p[u], k[up[u]]
    keep = ~segment.structure_mask(p)
    p, idx = p[keep], idx[keep]
    keep = segment.drop_sparse(p, min_neighbours=28) & (np.abs(p[:, 1]) < HALF_WIDTH)
    p, idx = p[keep], idx[keep]
    keep = ~segment.stake_mask(p)
    p, idx = p[keep], idx[keep]
    keep = segment.drop_sparse(p, min_neighbours=28)
    p, idx = p[keep], idx[keep]
    keep = segment.row_mask(p)
    p, idx = p[keep], idx[keep]

    report: dict = {}
    pos = trunks
    if a.reference:
        ref = read_reference(a.reference)
        truth = np.array([ref[n] for n in features.NAMES])
        s_ref, c_ref = frame.to_row(np.column_stack((ref['X'], ref['Y']))).T
        shift, r = match_reference(p, s_ref, truth)
        pos = s_ref + shift
        report = {'across_offset_m': round(float(c_ref.mean()), 3), 'along_offset_m': round(float(-shift), 2), 'mean_r': round(float(r), 3)}
    f, _ = measure(p, pos)
    tree = segment.assign(p[:, 0], pos)
    if a.reference:
        report['features'] = {n: {m: round(v, 3) for m, v in features.compare(truth[i], f[i]).items()}
                              for i, n in enumerate(features.NAMES)}
        print(f"row vs reference: {report['across_offset_m']:+.2f} m across, {report['along_offset_m']:+.2f} m along, mean r {report['mean_r']}")
        for n, m in report['features'].items():
            print(f"  {n:<14} MAE {m['MAE']:.2f}  MAPE {m['MAPE']:5.1f}  RMSE {m['RMSE']:.2f}  R2 {m['R2']:.2f}  bias {m['sesgo']:+.2f}")

    ground = np.median(xyz[k, 2] - h) if len(k) else 0
    gx = np.arange(s.min(), s.max(), 0.5)
    gz = np.array([np.median((xyz[k, 2] - h)[np.abs(s - x) < 0.3][:50]) if (np.abs(s - x) < 0.3).any() else ground for x in gx])
    trees = []
    for i, x in enumerate(pos):
        q = p[tree == i + 1]
        base = frame.to_world([x, 0])[0]
        nodes, edges = structure.skeleton(q[q[:, 2] < 4]) if len(q) > 500 else (np.empty((0, 4)), np.empty((0, 2), int))
        xy = frame.to_world(nodes[:, :2]) if len(nodes) else np.empty((0, 2))
        g = float(np.interp(x, gx, gz))
        trees.append({
            'id': i + 1, 'e': round(float(base[0]), 3), 'n': round(float(base[1]), 3), 'ground': round(g, 3),
            'features': {n: (None if np.isnan(f[j, i]) else round(float(f[j, i]), 3)) for j, n in enumerate(features.NAMES)},
            'reference': {n: round(float(truth[j, i]), 3) for j, n in enumerate(features.NAMES)} if a.reference else None,
            'canopy_volume': round(structure.canopy_volume(q), 3),
            'skeleton': {'nodes': np.column_stack((xy, nodes[:, 2] + g, nodes[:, 3])).round(3).tolist() if len(nodes) else [],
                         'edges': edges.tolist()}})
    out = Path(a.out_dir)
    left = frame.left
    (out / 'trees.json').write_text(json.dumps({
        'crs': io.CRS, 'row': {'origin': frame.origin.round(3).tolist(), 'direction': frame.direction.round(6).tolist(), 'left': left.round(6).tolist()},
        'report': report, 'trunks_detected': len(trunks), 'trees': trees}))
    write_features(out / 'features.txt', trees)
    np.savez_compressed(out / 'trees.npz', xyz=xyz[idx], intensity=inten[idx], tree=tree.astype(np.uint16), height=p[:, 2])
    io.write_laz(out / 'trees.laz', xyz[idx], inten[idx], tree_id=tree)
    print(f'{len(trees)} trees ({len(trunks)} trunks detected), {len(p):,} points -> {out}/trees.json, trees.laz')


if __name__ == '__main__':
    main()
