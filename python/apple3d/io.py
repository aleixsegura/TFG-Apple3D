"""Reading sensor exports and caching the LiDAR text file as binary arrays."""
from __future__ import annotations

import io
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from pyproj import Transformer

CRS = 'EPSG:25831'
_TO_UTM = Transformer.from_crs('EPSG:4326', CRS, always_xy=True)
_BLOCK = 192 * 1024 * 1024


@dataclass
class Gnss:
    t: NDArray[np.float64]
    enu: NDArray[np.float64]  # easting, northing, altitude


@dataclass
class Imu:
    t: NDArray[np.float64]
    rpy: NDArray[np.float64]  # degrees, as exported by read_rosbag.py
    gyro: NDArray[np.float64]  # rad/s
    acc: NDArray[np.float64]  # m/s2


@dataclass
class Lidar:
    """Points in sensor axes (x forward, y left, z up), in acquisition order."""
    scan_t: NDArray[np.float64]  # one timestamp per sweep
    scan: NDArray[np.int32]      # sweep index of every point
    xyz: NDArray[np.float32]
    intensity: NDArray[np.float32]


def lonlat_columns(header: str, rows: NDArray[np.float64]) -> tuple[int, int]:
    """Return the (longitude, latitude) column indices.

    Exports exist with both column orders, and for a while the header did not
    match the content, so header and values must agree. The study area (Lleida)
    has latitudes near 41 and longitudes near 0, so the values are unambiguous.
    """
    lat = 1 if abs(np.median(rows[:, 1])) > abs(np.median(rows[:, 2])) else 2
    lon = 3 - lat
    if not (35 < np.median(rows[:, lat]) < 45 and -10 < np.median(rows[:, lon]) < 5):
        raise ValueError(f'GNSS coordinates outside the Iberian Peninsula (header: {header.strip()!r})')
    return lon, lat


def read_gnss(path: str | Path) -> Gnss:
    with open(path) as f:
        header = f.readline()
    d = np.loadtxt(path, skiprows=1)
    lon, lat = lonlat_columns(header, d)
    e, n = _TO_UTM.transform(d[:, lon], d[:, lat])
    d = np.column_stack((d[:, 0], e, n, d[:, 3]))
    d = d[np.unique(d[:, 0], return_index=True)[1]]
    return Gnss(d[:, 0], d[:, 1:])


def read_imu(path: str | Path) -> Imu:
    d = np.loadtxt(path, skiprows=1)
    d = d[np.unique(d[:, 0], return_index=True)[1]]
    return Imu(d[:, 0], d[:, 1:4], d[:, 4:7], d[:, 7:10])


def _parse(args: tuple[str, int, int]) -> tuple[NDArray, NDArray]:
    import polars as pl
    path, start, stop = args
    with open(path, 'rb') as f:
        f.seek(start)
        block = f.read(stop - start)
    df = pl.read_csv(io.BytesIO(block), separator='\t', has_header=False,
                     schema={'t': pl.Float64, 'x': pl.Float32, 'y': pl.Float32, 'z': pl.Float32, 'i': pl.Float32})
    return df['t'].to_numpy(), df.select('x', 'y', 'z', 'i').to_numpy()


def _blocks(path: Path) -> list[tuple[str, int, int]]:
    size, cuts = os.path.getsize(path), []
    with open(path, 'rb') as f:
        f.readline()
        pos = f.tell()
        while pos < size:
            cuts.append(pos)
            f.seek(min(pos + _BLOCK, size))
            f.readline()
            pos = f.tell()
    return [(str(path), a, b) for a, b in zip(cuts, cuts[1:] + [size])]


def convert_lidar(txt: str | Path, cache: str | Path, workers: int = 4) -> Path:
    """Convert the ASCII export once into ``.npy`` arrays that can be memory-mapped."""
    os.environ.setdefault('POLARS_MAX_THREADS', '2')
    txt, cache = Path(txt), Path(cache)
    cache.mkdir(parents=True, exist_ok=True)
    times, base, n = [], 0, 0
    with open(cache / 'xyzi.f32', 'wb') as fp, open(cache / 'scan.i32', 'wb') as fs, \
            ProcessPoolExecutor(workers) as pool:
        for t, xyzi in pool.map(_parse, _blocks(txt)):
            # Sweeps are contiguous runs of the same timestamp; a run can span two blocks.
            new = np.r_[not times or t[0] != times[-1], t[1:] != t[:-1]]
            times.extend(t[new])
            idx = base + np.cumsum(new) - 1
            base = len(times)
            idx.astype(np.int32).tofile(fs)
            xyzi.astype(np.float32).tofile(fp)
            n += len(t)
    np.save(cache / 'scan_t.npy', np.asarray(times))
    return cache


def load_lidar(cache: str | Path) -> Lidar:
    cache = Path(cache)
    xyzi = np.memmap(cache / 'xyzi.f32', np.float32, 'r').reshape(-1, 4)
    return Lidar(np.load(cache / 'scan_t.npy'), np.memmap(cache / 'scan.i32', np.int32, 'r'), xyzi[:, :3], xyzi[:, 3])


def write_laz(path: str | Path, xyz: NDArray, intensity: NDArray, gps_time: NDArray | None = None,
              tree_id: NDArray | None = None) -> None:
    """Write a compressed LAZ with the CRS embedded in the header."""
    import laspy
    from pyproj import CRS as Crs
    header = laspy.LasHeader(point_format=6, version='1.4')
    header.offsets, header.scales = np.floor(xyz.min(0)), [0.001] * 3
    header.add_crs(Crs.from_user_input(CRS))
    if tree_id is not None:
        header.add_extra_dim(laspy.ExtraBytesParams('tree_id', np.uint16))
    las = laspy.LasData(header)
    las.x, las.y, las.z = xyz.T
    las.intensity = np.clip(intensity, 0, 65535).astype(np.uint16)
    if gps_time is not None:
        las.gps_time = gps_time
    if tree_id is not None:
        las.tree_id = tree_id.astype(np.uint16)
    las.write(str(path))
