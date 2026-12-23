"""Download the public context of the plot: ICGC orthophoto and territorial LiDAR, SIGPAC enclosures.

    python -m apple3d.site.download            # box in web/site.json -> data/site/

LiDAR sheets (~300 MB per km2) are clipped to the box and then deleted.
"""
from __future__ import annotations

import json
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / 'data' / 'site'
LIDAR = ('https://datacloud.icgc.cat/datacloud/lidar-territorial/laz_unzip/full10km{e10}{n10}/'
         'lidar-territorial-v3r1-full1km{e}{n}-2021-2023.laz')
ORTHO = ('https://geoserveis.icgc.cat/servei/catalunya/orto-territorial/wms?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap'
         '&LAYERS=ortofoto_color_vigent&STYLES=&CRS=EPSG:25831&BBOX={x0},{y0},{x1},{y1}&WIDTH={w}&HEIGHT={h}&FORMAT=image/jpeg')
SIGPAC = 'https://sigpac-hubcloud.es/ogcapi/collections/recintos/items?f=json&limit=2000&bbox={},{},{},{}'


def box() -> dict:
    return json.loads((ROOT / 'web' / 'site.json').read_text())['box']


def get(url: str, path: Path, timeout: int = 900) -> Path:
    if not path.exists():
        part = path.with_suffix(path.suffix + '.part')
        subprocess.run(['curl', '-sS', '-f', '--compressed', '--retry', '3', '-m', str(timeout), '-A', 'Mozilla/5.0', url,
                        '-o', str(part)], check=True)
        part.replace(path)
    return path


def ortho(b: dict, px: float, name: str, margin: float = 0) -> Path:
    x0, y0, x1, y1 = b['x0'] - margin, b['y0'] - margin, b['x1'] + margin, b['y1'] + margin
    return get(ORTHO.format(x0=x0, y0=y0, x1=x1, y1=y1, w=round((x1 - x0) / px), h=round((y1 - y0) / px)), OUT / name)


def sheets(b: dict) -> list[tuple[int, int]]:
    return [(e, n) for e in range(b['x0'] // 1000, b['x1'] // 1000 + 1) for n in range(b['y0'] // 1000, b['y1'] // 1000 + 1)]


def lidar(b: dict) -> Path:
    import laspy
    clip = OUT / 'lidar.npz'
    if clip.exists():
        return clip
    names = sheets(b)
    urls = [LIDAR.format(e10=e // 10, n10=(n // 10) % 100, e=e, n=f'{n % 1000:03d}') for e, n in names]
    with ThreadPoolExecutor(4) as ex:
        files = list(ex.map(lambda a: get(a[1], OUT / f'sheet_{a[0][0]}_{a[0][1]}.laz'), zip(names, urls)))

    def cut(f: Path):
        out = []
        with laspy.open(f) as r:
            for p in r.chunk_iterator(4_000_000):
                x, y = np.asarray(p.x), np.asarray(p.y)
                m = (x >= b['x0']) & (x <= b['x1']) & (y >= b['y0']) & (y <= b['y1'])
                if m.any():
                    out.append(np.column_stack((x[m], y[m], np.asarray(p.z)[m], np.asarray(p.classification)[m])))
        return np.vstack(out) if out else np.empty((0, 4))

    pts = np.vstack([cut(f) for f in files])
    np.savez_compressed(clip, points=pts)
    for f in files:
        f.unlink()
    print(f'ICGC LiDAR: {len(pts):,} points in the box')
    return clip


def main() -> None:
    from pyproj import Transformer
    OUT.mkdir(parents=True, exist_ok=True)
    b = box()
    ortho(b, 0.1, 'ortho.jpg')
    ortho(b, 0.5, 'ortho_far.jpg', margin=600)
    lon, lat = Transformer.from_crs(25831, 4258, always_xy=True).transform([b['x0'], b['x1']], [b['y0'], b['y1']])
    get(SIGPAC.format(lon[0], lat[0], lon[1], lat[1]), OUT / 'sigpac.geojson')
    lidar(b)


if __name__ == '__main__':
    main()
