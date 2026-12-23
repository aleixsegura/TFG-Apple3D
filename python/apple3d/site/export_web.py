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
from .download import OUT as SITE
from .download import ROOT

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
    z = gaussian_filter(z, 1)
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


def thesis_cloud(track: str, sensor: str, n: int) -> np.ndarray:
    """The thesis formula (y-left sensor with clockwise heading) on the same data, with the heading aligned to the GNSS."""
    cfg = SENSORS[sensor]
    lidar = io.load_lidar(ROOT / 'data' / 'cache' / f'{sensor}_{track}')
    src = ROOT / 'data' / sensor / track
    traj = trajectory.build(io.read_gnss(src / f'gnss_{track}.txt'), io.read_imu(src / f'imu_{track}.txt'))
    step = max(1, len(lidar.scan) // (3 * n))
    x, t = np.array(lidar.xyz[::step], np.float64), lidar.scan_t[np.array(lidar.scan[::step])]
    k = (np.linalg.norm(x, axis=1) < 4) & (np.linalg.norm(x, axis=1) > 1) & (t > traj.t[0] + 9) & (t < traj.t[-1])
    x, t = (x[k] + cfg['lever']) * [1, -1, 1], t[k]
    f = lambda v: np.interp(t, traj.t, v)
    return transform.world_from_body(0, f(traj.pitch), f(traj.heading)).apply(x) + np.column_stack([f(traj.pos[:, i]) for i in range(3)])


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--results', default=ROOT / 'results' / 'apple3d', type=Path)
    p.add_argument('--reference', default=ROOT / 'Viametris.txt', type=Path)
    p.add_argument('--voxel', type=float, default=0.03, help='voxel for points outside the measured trees (m)')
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
    Image.open(SITE / 'ortho.jpg').save(out / 'ortho.jpg', quality=88)
    Image.open(SITE / 'ortho_far.jpg').save(out / 'ortho_far.jpg', quality=80)

    trees = json.loads((a.results / 'trees.json').read_text())
    te = np.array([[t['e'], t['n'], t['ground']] for t in trees['trees']])
    dz = float(np.median(te[:, 2] - ground(te[:, 0], te[:, 1])))
    frame = segment.RowFrame(np.array(trees['row']['origin']), np.array(trees['row']['direction']))

    # Measured trees at full detail; everything else voxelised.
    tr = np.load(a.results / 'trees.npz')
    tx, ti, tid = tr['xyz'], tr['intensity'], tr['tree']
    full = np.load(a.results / 'ouster_go_refined.npz')
    fx, fi = full['xyz'], full['intensity']
    sub = slice(None, None, 3)
    fx, fi = fx[sub], fi[sub]
    k = segment.voxel_unique(fx - fx.min(0), a.voxel)
    fx, fi = fx[k], fi[k]
    cells = lambda q: np.floor((q - [o[0], o[1], 0]) / 0.04).astype(np.int64) @ np.array([1, 100003, 10000600009])
    keep = ~np.isin(cells(fx), np.unique(cells(tx)))
    xyz = np.vstack((tx, fx[keep]))
    inten = np.r_[ti, fi[keep]]
    ids = np.r_[tid, np.zeros(keep.sum(), int)]
    # Log scale: reflectance spans three orders of magnitude.
    lv = np.log1p(inten)
    q = np.percentile(lv, [2, 98])
    iv = np.clip((lv - q[0]) / (q[1] - q[0]) * 255, 0, 255)
    cloud = chunks(view(xyz[:, 0], xyz[:, 1], xyz[:, 2] - dz), iv, ids, frame.to_row(xyz)[:, 0], 5.0, out / 'cloud.bin')

    th = thesis_cloud('go', 'ouster', 700_000)
    thesis = chunks(view(th[:, 0], th[:, 1], th[:, 2] - dz), np.full(len(th), 128), np.zeros(len(th)), frame.to_row(th)[:, 0], 10.0, out / 'thesis.bin')

    # Surroundings from the ICGC flight: vegetation and buildings outside the scanned rows.
    s = ctx[np.isin(ctx[:, 3], (3, 4, 5, 6))]
    sc = frame.to_row(s)
    s = s[~((sc[:, 0] > -6) & (sc[:, 0] < 78) & (np.abs(sc[:, 1] - 2) < 3))]
    context = chunks(view(s[:, 0], s[:, 1], s[:, 2]), s[:, 3], np.zeros(len(s)), s[:, 0], 65.0, out / 'context.bin')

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

    tj = json.loads((a.results / 'ouster_go_trajectory.json').read_text())
    e = np.array(tj['enu'])
    sig = json.loads((SITE / 'sigpac.geojson').read_text())
    from pyproj import Transformer
    to = Transformer.from_crs(4326, 25831, always_xy=True)
    code = site['sigpac'].split(':')
    plots = []
    for f in sig['features']:
        pr = f['properties']
        ring = f['geometry']['coordinates'][0] if f['geometry']['type'] == 'Polygon' else f['geometry']['coordinates'][0][0]
        x, y = to.transform(*np.array(ring)[:, :2].T)
        this = [str(pr[c]) for c in ('provincia', 'municipio', 'agregado', 'zona', 'poligono', 'parcela', 'recinto')] == code
        plots.append({'this': this, 'ring': np.column_stack((x - o[0], o[1] - y)).round(2).tolist()})
    (out / 'site.json').write_text(json.dumps({
        **site, 'lonlat': [round(v, 6) for v in lonlat], 'base': base, 'vertical_shift': round(dz, 3),
        'terrain': {'nx': z.shape[1], 'nz': z.shape[0], 'step': STEP, 'x0': b['x0'] - o[0], 'z0': o[1] - b['y1'], 'scale': 0.001},
        'far_margin': 600, 'cloud': cloud, 'thesis': thesis, 'context': context, 'plots': plots,
        'trajectory': {'t': tj['t'], 'pos': view(e[:, 0], e[:, 1], e[:, 2] - dz).round(3).tolist(), 'heading': tj['heading'], 'speed': tj['speed']}}))
    print(f'cloud {cloud["points"]:,} points ({(out / "cloud.bin").stat().st_size / 1e6:.0f} MB), thesis {thesis["points"]:,}, '
          f'surroundings {context["points"]:,}; vertical shift {dz:.3f} m')


if __name__ == '__main__':
    main()
