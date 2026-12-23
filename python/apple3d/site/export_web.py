"""Build the viewer data: terrain, orthophoto, surroundings, real cloud and trees.

    python -m apple3d.site.export_web          # -> web/public/data/

Viewer axes: x east, y up, z south, metres, origin in web/site.json. Heights use
the ICGC terrain; the cloud gets a constant vertical shift, reported in site.json.
"""
from __future__ import annotations

import argparse
import json
from datetime import UTC, datetime
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.interpolate import (
    LinearNDInterpolator,
    NearestNDInterpolator,
    RegularGridInterpolator,
)
from scipy.ndimage import gaussian_filter

from .. import features, io, light, segment, trajectory, transform
from ..reconstruct import SENSORS
from ..trees import read_reference
from . import ground as soil
from .download import OUT as SITE
from .download import ROOT
from .shade import Canopy

STEP = 0.5
DAYS = [(3, 21), (4, 21), (6, 21), (9, 21), (11, 14), (12, 21)]
rng = np.random.default_rng(0)


def terrain(b: dict, pts: np.ndarray) -> tuple[np.ndarray, RegularGridInterpolator]:
    g = pts[pts[:, 3] == 2]
    key = np.floor(g[:, :2] / 0.25).astype(np.int64)
    g = g[np.unique(key, axis=0, return_index=True)[1]]
    c = np.array([b['x0'], b['y0']])
    x, y = np.arange(b['x0'], b['x1'] + STEP / 2, STEP), np.arange(b['y1'], b['y0'] - STEP / 2, -STEP)
    xx, yy = np.meshgrid(x, y)
    z = LinearNDInterpolator(g[:, :2] - c, g[:, 2])(xx - c[0], yy - c[1])
    hole = np.isnan(z)
    z[hole] = NearestNDInterpolator(g[:, :2] - c, g[:, 2])(xx[hole] - c[0], yy[hole] - c[1])
    z = gaussian_filter(soil.remove_bumps(z, STEP), 1)
    return z, RegularGridInterpolator((y[::-1], x), z[::-1], bounds_error=False, fill_value=None)


def pack(xyz: np.ndarray, a: np.ndarray, b: np.ndarray, lo: np.ndarray, scale: float) -> bytes:
    """8 bytes per point: x, y, z as uint16 plus two uint8 attributes."""
    out = np.zeros(len(xyz), np.dtype([('p', '<u2', 3), ('a', 'u1'), ('b', 'u1')]))
    out['p'] = np.clip(np.round((xyz - lo) / scale), 0, 65535)
    out['a'], out['b'] = a, b
    return out.tobytes()


def chunks(xyz: np.ndarray, a: np.ndarray, b: np.ndarray, along: np.ndarray, size: float, path: Path) -> dict:
    """Chunks along the row; inside each one the order is random, so any prefix is a uniform subsample (LOD)."""
    lo = xyz.min(0)
    scale = float(np.ptp(xyz, axis=0).max() / 65000)
    k = np.floor((along - along.min()) / size).astype(int)
    order = np.lexsort((rng.random(len(k)), k))
    count = np.bincount(k)
    path.write_bytes(pack(xyz[order], a[order], b[order], lo, scale))
    start, meta = 0, []
    for n in count:
        if n:
            q = xyz[order[start:start + n]]
            meta.append({'start': start, 'count': int(n), 'min': q.min(0).round(2).tolist(), 'max': q.max(0).round(2).tolist()})
        start += int(n)
    return {'file': path.name, 'points': len(xyz), 'min': lo.tolist(), 'scale': scale, 'chunks': meta}


def thesis_cloud(track: str, sensor: str, n: int, frame: segment.RowFrame, ground: float) -> np.ndarray:
    """The measured row placed by the thesis formula (y-left sensor with clockwise heading), heading aligned to the GNSS."""
    cfg = SENSORS[sensor]
    lidar = io.load_lidar(ROOT / 'data' / 'cache' / f'{sensor}_{track}')
    src = ROOT / 'data' / sensor / track
    traj = trajectory.build(io.read_gnss(src / f'gnss_{track}.txt'), io.read_imu(src / f'imu_{track}.txt'))
    step = max(1, len(lidar.scan) // (12 * n))
    x, t = np.array(lidar.xyz[::step], np.float64), lidar.scan_t[np.array(lidar.scan[::step])]
    k = (np.linalg.norm(x, axis=1) < 4) & (np.linalg.norm(x, axis=1) > 1) & (t > traj.t[0] + 9) & (t < traj.t[-1])
    x, t = x[k] + cfg['lever'], t[k]
    f = lambda v: np.interp(t, traj.t, v)
    rot, pos = transform.world_from_body(0, f(traj.pitch), f(traj.heading)), np.column_stack([f(traj.pos[:, i]) for i in range(3)])
    true = rot.apply(x) + pos  # correct side: selects the points that belong to the measured row
    row = (np.abs(frame.to_row(true)[:, 1]) < 0.6) & (true[:, 2] > ground + 0.3)
    return rot[row].apply(x[row] * [1, -1, 1]) + pos[row]


def dense(raw: dict, xyz: np.ndarray, tree: np.ndarray, cell: float = 0.01) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Every scan point in the space of the measured trees, averaged in 1 cm cells. For display only: the features use the 2 cm cloud."""
    lo, near = xyz.min(0) - 0.1, 0.025
    k = np.flatnonzero(((raw['xyz'] > lo) & (raw['xyz'] < xyz.max(0) + 0.1)).all(1))
    x = raw['xyz'][k]
    n = (np.ptp(np.vstack((lo, xyz.max(0) + 0.1)), 0) / cell).astype(np.int64) + 3

    def key(p: np.ndarray, size: float) -> np.ndarray:
        i = np.floor((p - lo) / size).astype(np.int64)
        return (i[:, 0] * n[1] + i[:, 1]) * n[2] + i[:, 2]

    own, first = np.unique(key(xyz, near), return_index=True)
    kx = key(x, near)
    at = np.searchsorted(own, kx).clip(0, len(own) - 1)
    ok = own[at] == kx
    x, k, tid = x[ok], k[ok], tree[first[at[ok]]]
    _, first, inv, count = np.unique(key(x, cell), return_index=True, return_inverse=True, return_counts=True)
    mean = np.column_stack([np.bincount(inv, x[:, i] - lo[i]) / count for i in range(3)]) + lo
    return mean, np.expm1(np.bincount(inv, np.log1p(raw['intensity'][k])) / count), tid[first]


def nibbles(high: np.ndarray, low: np.ndarray) -> np.ndarray:
    """Two values from 0 to 1 in one byte, dithered so that the 16 steps do not show."""
    a, b = (np.clip(np.floor(v * 15 + rng.random(len(v))), 0, 15) for v in (high, low))
    return (a * 16 + b).astype(np.uint8)


def ground_layers(b: dict, frame: segment.RowFrame, trees: np.ndarray, raw: dict, out: Path) -> dict:
    """Orthophoto and the layers that add detail to it. Returns where the row strip lies."""
    color, infrared = (np.asarray(Image.open(SITE / f'{n}_2024.png').convert('RGB')) for n in ('color', 'infrared'))
    h, w = color.shape[:2]
    px = (b['x1'] - b['x0']) / w
    e, n = np.meshgrid(b['x0'] + (np.arange(w) + 0.5) * px, b['y1'] - (np.arange(h) + 0.5) * px)
    across = frame.to_row(np.column_stack((e.ravel(), n.ravel())))[:, 1].reshape(h, w)
    rgb, veg = soil.clean(color, soil.vegetation(infrared), across, frame.direction, px)
    up = lambda a: Image.fromarray((np.clip(a, 0, 1) * 255).round().astype(np.uint8)).resize((2 * w, 2 * h), Image.LANCZOS)
    Image.fromarray(color).resize((2 * w, 2 * h), Image.LANCZOS).save(out / 'ortho.webp', quality=88)
    up(rgb / 255).save(out / 'ground.webp', quality=88)
    up(np.dstack((veg, veg, veg))).save(out / 'mask.webp', quality=92)

    s = frame.to_row(trees)[:, 0]
    s0, length = float(s.min()) - 2, float(np.ptp(s)) + 4
    rc = frame.to_row(raw['xyz']) - [s0, 0]
    soil.save(soil.relief(rc, raw['xyz'][:, 2], raw['intensity'], length), out / 'relief.webp', quality=92)
    return {'s0': s0, 'length': length, 'across': soil.ACROSS, 'depth': soil.DEPTH, 'cell': soil.CELL}


def ground_shade(canopy: Canopy, strip: dict, out: Path, half: float = 5, cell: float = 0.04) -> dict:
    """Shade of the row on the ground: R sun, G sky. Same axes as the relief strip, ``half`` metres to each side."""
    w, h = round(strip['length'] / cell), round(2 * half / cell)
    s, c = np.meshgrid((np.arange(w) + 0.5) * cell + strip['s0'], (np.arange(h) + 0.5) * cell - half)
    (ox, oz), (dx, dz) = strip['origin'], strip['dir']
    x, z = ox + s * dx + c * dz, oz + s * dz - c * dx
    p = np.column_stack((x.ravel(), np.full(x.size, canopy.lo[1] + 4 * canopy.cell - 0.1), z.ravel()))
    img = np.dstack([f(p, k=3.5).reshape(h, w) for f in (canopy.sun, canopy.sky)] + [np.zeros((h, w))])
    soil.save(img, out / 'shade.webp', quality=90)
    return {'half': half}


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--results', default=ROOT / 'results' / 'apple3d', type=Path)
    p.add_argument('--reference', default=ROOT / 'Viametris.txt', type=Path)
    a = p.parse_args()
    out = ROOT / 'web' / 'public' / 'data'
    out.mkdir(parents=True, exist_ok=True)
    site = json.loads((ROOT / 'web' / 'site.json').read_text())
    b, o = site['box'], np.array(site['origin'], float)

    ctx = np.load(SITE / 'lidar.npz')['points']
    z, dtm = terrain(b, ctx)
    base = float(np.floor(z.min()))
    ground = lambda e, n: dtm(np.column_stack((n, e)))
    view = lambda e, n, h: np.column_stack((e - o[0], h - base, o[1] - n))
    np.round((z - base) * 1000).astype('<u2').tofile(out / 'terrain.bin')

    trees = json.loads((a.results / 'trees.json').read_text())
    te = np.array([[t['e'], t['n'], t['ground']] for t in trees['trees']])
    dz = float(np.median(te[:, 2] - ground(te[:, 0], te[:, 1])))
    frame = segment.RowFrame(np.array(trees['row']['origin']), np.array(trees['row']['direction']))

    # Only the measured row: no opposite row, alley soil, posts or wires.
    tr = np.load(a.results / 'trees.npz')
    own = tr['tree'] > 0  # the row's end posts belong to no tree
    tx, tid = tr['xyz'][own], tr['tree'][own]
    # Log scale: reflectance spans three orders of magnitude.
    with np.load(a.results / 'ouster_go_refined.npz') as f:
        raw = {k: f[k] for k in ('xyz', 'intensity')}
    q = np.percentile(np.log1p(tr['intensity'][own]), [2, 98])
    hd, inten, hid = dense(raw, tx, tid)
    refl = np.clip((np.log1p(inten) - q[0]) / (q[1] - q[0]), 0, 1)
    strip = ground_layers(b, frame, tx, raw, out)
    fo = frame.origin
    strip |= {'origin': [float(fo[0] - o[0]), float(o[1] - fo[1])], 'dir': [float(frame.direction[0]), float(-frame.direction[1])]}
    pts = view(hd[:, 0], hd[:, 1], hd[:, 2] - dz)
    canopy = Canopy(pts)
    attr, along = nibbles(refl, canopy.on_itself(pts)), frame.to_row(hd)[:, 0]
    strip['shade'] = ground_shade(canopy, strip, out)['half']
    cloud = chunks(pts, attr, hid, along, 5.0, out / 'cloud.bin')
    k = rng.permutation(len(pts))[:900_000]            # phones
    lite = chunks(pts[k], attr[k], hid[k], along[k], 5.0, out / 'cloud_lite.bin')

    th = thesis_cloud('go', 'ouster', 700_000, frame, float(np.median(te[:, 2])))
    thesis = chunks(view(th[:, 0], th[:, 1], th[:, 2] - dz), np.full(len(th), 143), np.zeros(len(th)), frame.to_row(th)[:, 0], 10.0, out / 'thesis.bin')

    # Light: 5 cm voxels of the measured trees.
    vox, idx = np.unique(np.floor((tx - [o[0], o[1], 0]) / 0.05).astype(np.int64), axis=0, return_index=True)
    m = tid[idx] > 0
    vox, vt = (vox[m] + 0.5) * 0.05, tid[idx][m].astype(int)
    lonlat = io._TO_UTM.transform(o[0], o[1], direction='INVERSE')
    year = 2024
    days = {f'{mo:02d}-{d:02d}': light.daily_energy(vox, vt, len(te), datetime(year, mo, d, tzinfo=UTC), lonlat[1], lonlat[0]) for mo, d in DAYS}
    (out / 'light.json').write_text(json.dumps({'year': year, 'days': days}))

    ref = read_reference(str(a.reference)) if a.reference.exists() else None
    items = []
    for i, t in enumerate(trees['trees']):
        sk = np.array(t['skeleton']['nodes']).reshape(-1, 4)
        items.append({'id': t['id'], 'pos': view(te[i:i + 1, 0], te[i:i + 1, 1], te[i:i + 1, 2] - dz)[0].round(3).tolist(),
                      'utm': [t['e'], t['n']], 'features': t['features'], 'reference': t['reference'], 'canopy_volume': t['canopy_volume'],
                      'skeleton': {'nodes': np.column_stack((view(sk[:, 0], sk[:, 1], sk[:, 2] - dz), sk[:, 3])).round(3).tolist() if len(sk) else [],
                                   'edges': t['skeleton']['edges']},
                      'reference_pos': view(ref['X'][i:i + 1], ref['Y'][i:i + 1], ground(ref['X'][i:i + 1], ref['Y'][i:i + 1]))[0].round(3).tolist() if ref else None})
    # Twin schema: a tree keeps its id and accumulates dated observations.
    (out / 'trees.json').write_text(json.dumps({
        'features': features.NAMES, 'report': trees['report'], 'trees': items,
        'campaigns': [{'id': '2024-11-14', 'date': '2024-11-14', 'sensor': 'Ouster OS0-128', 'values': {
            str(t['id']): {**t['features'], 'canopy_volume': t['canopy_volume']} for t in trees['trees']}}]}))

    (out / 'site.json').write_text(json.dumps({
        **site, 'lonlat': [round(v, 6) for v in lonlat], 'base': base, 'vertical_shift': round(dz, 3),
        'terrain': {'nx': z.shape[1], 'nz': z.shape[0], 'step': STEP, 'x0': b['x0'] - o[0], 'z0': o[1] - b['y1'], 'scale': 0.001},
        'strip': strip, 'cloud': cloud, 'cloud_lite': lite, 'thesis': thesis}))
    print(f'cloud {cloud["points"]:,} points ({(out / "cloud.bin").stat().st_size / 1e6:.0f} MB), thesis {thesis["points"]:,}; '
          f'vertical shift {dz:.3f} m')


if __name__ == '__main__':
    main()
