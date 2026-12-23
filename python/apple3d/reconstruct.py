"""Command line: sensor exports -> corrected, georeferenced cloud.

    python -m apple3d.reconstruct ouster go --data-dir data --out-dir results/apple3d
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from . import deskew, io, register, trajectory, transform

# Lever arms are those measured in the thesis (python/src/config.py). Latencies were
# estimated on ouster/go: LiDAR vs gyroscope rates (0.16 s) and LiDAR vs GNSS speed (+0.08 s).
SENSORS = {
    'ouster': {'lever': (-0.036, 0.0, 0.69), 'period': 0.05, 'lidar_latency': 0.16, 'gnss_latency': 0.24},
    'livox': {'lever': (-0.034, 0.020, 1.861), 'period': None, 'lidar_latency': 0.0, 'gnss_latency': 0.0},
}
CHUNK = 12_000_000


def direct(lidar: io.Lidar, traj: trajectory.Trajectory, cfg: dict, r_min: float, r_max: float, step: int = 1,
           min_speed: float = 0.3) -> dict[str, NDArray]:
    """Georeference every point inside the range limits while the vehicle is moving."""
    moving = traj.t[traj.speed > min_speed]
    out: dict[str, list] = {'xyz': [], 't': [], 'i': [], 'scan': []}
    for a in range(0, len(lidar.scan), CHUNK):
        x = np.array(lidar.xyz[a:a + CHUNK:step])
        sc, it = np.array(lidar.scan[a:a + CHUNK:step]), np.array(lidar.intensity[a:a + CHUNK:step])
        r2 = np.einsum('ij,ij->i', x, x)
        k = (r2 > r_min ** 2) & (r2 < r_max ** 2)
        x, sc, it = x[k], sc[k], it[k]
        stamp = lidar.scan_t[sc]
        t = deskew.point_times(stamp, x, cfg['lidar_latency'], cfg['period']) if cfg['period'] else stamp - cfg['lidar_latency']
        k = (t > moving[0]) & (t < moving[-1])
        rot, pos = traj.at(t[k])
        for key, v in zip(out, (transform.apply(rot, pos, x[k], np.array(cfg['lever'])), t[k], it[k], sc[k])):
            out[key].append(v)
    return {k: np.concatenate(v) for k, v in out.items()}


def refine(cloud: dict[str, NDArray], traj: trajectory.Trajectory, iterations: int = 3, sweeps: int = 4,
           log=print) -> NDArray[np.float64]:
    xyz = cloud['xyz']
    first = cloud['scan'][0]
    g = (cloud['scan'] - first) // sweeps
    n = g[-1] + 1
    gt = np.array([cloud['t'][i] for i in np.searchsorted(g, np.arange(n))]) + sweeps * 0.025
    centers = traj.at(gt)[1]
    sub = np.arange(0, len(xyz), max(1, len(xyz) // 12_000_000))
    for it in range(iterations):
        xi, ok, err = register.group_corrections(xyz[sub], g[sub], centers)
        s = register.smooth(xi, ok, sweeps * 0.05)
        log(f'  iteration {it + 1}: {ok.sum()}/{n} groups, median GICP error {np.median(err[ok]):.4f}, '
            f'correction rms {1000 * np.sqrt((s[:, 3:] ** 2).sum(1).mean()):.1f} mm, '
            f'{np.degrees(np.sqrt((s[:, :3] ** 2).sum(1).mean())):.3f} deg')
        for a in range(0, len(xyz), CHUNK):
            xyz[a:a + CHUNK] = register.apply(xyz[a:a + CHUNK], cloud['t'][a:a + CHUNK], gt, centers, s)
    return xyz


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('sensor', choices=SENSORS)
    p.add_argument('track', choices=['go', 'back', 'loop'])
    p.add_argument('--data-dir', default='data')
    p.add_argument('--out-dir', default='results/apple3d')
    p.add_argument('--range', type=float, nargs=2, default=(1.0, 5.0), metavar=('MIN', 'MAX'))
    p.add_argument('--refine', action='store_true', help='scan-to-map refinement anchored to RTK')
    p.add_argument('--step', type=int, default=1, help='keep one point out of STEP')
    p.add_argument('--laz', action='store_true', help='also write a LAZ file (EPSG:25831)')
    a = p.parse_args()

    t0 = time.time()
    src, cfg = Path(a.data_dir) / a.sensor / a.track, SENSORS[a.sensor]
    cache = Path(a.data_dir) / 'cache' / f'{a.sensor}_{a.track}'
    if not (cache / 'scan_t.npy').exists():
        print('Converting the LiDAR text file (only the first time)...')
        io.convert_lidar(src / f'lidar_{a.track}.txt', cache)
    lidar = io.load_lidar(cache)
    traj = trajectory.build(io.read_gnss(src / f'gnss_{a.track}.txt'), io.read_imu(src / f'imu_{a.track}.txt'),
                            gnss_latency=cfg['gnss_latency'])
    cloud = direct(lidar, traj, cfg, *a.range, step=a.step)
    print(f'{len(cloud["t"]):,} points georeferenced ({time.time() - t0:.0f} s)')
    if a.refine:
        cloud['xyz'] = refine(cloud, traj)
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    name = f'{a.sensor}_{a.track}' + ('_refined' if a.refine else '')
    np.savez(out / f'{name}.npz', xyz=cloud['xyz'], t=cloud['t'], intensity=cloud['i'])
    keep = slice(None, None, 10)
    (out / f'{a.sensor}_{a.track}_trajectory.json').write_text(json.dumps({
        't': (traj.t[keep] - traj.t[0]).round(3).tolist(), 'enu': traj.pos[keep].round(3).tolist(),
        'heading': (traj.heading[keep] % 360).round(2).tolist(), 'speed': traj.speed[keep].round(3).tolist()}))
    if a.laz:
        io.write_laz(out / f'{name}.laz', cloud['xyz'], cloud['i'], cloud['t'])
    print(f'{out / name}.npz ({time.time() - t0:.0f} s)')


if __name__ == '__main__':
    main()
