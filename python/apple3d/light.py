"""Direct light intercepted by each tree, by voxel projection along the sun rays.

Simplifications: occupied 5 cm voxels are opaque, only direct clear-sky light is
counted and only the scanned row casts shade. Useful to compare trees and dates,
not as an absolute radiation balance.
"""
from __future__ import annotations

from datetime import UTC, datetime

import numpy as np
from numpy.typing import NDArray


def sun_position(when: datetime, lat: float, lon: float) -> tuple[float, float]:
    """(elevation, azimuth clockwise from north) in degrees; NOAA low-precision formulas (~0.1 deg)."""
    d = (when.astimezone(UTC) - datetime(2000, 1, 1, 12, tzinfo=UTC)).total_seconds() / 86400
    g = np.radians((357.529 + 0.98560028 * d) % 360)
    lam = np.radians((280.459 + 0.98564736 * d + 1.915 * np.sin(g) + 0.020 * np.sin(2 * g)) % 360)
    eps = np.radians(23.439 - 0.00000036 * d)
    ra, dec = np.arctan2(np.cos(eps) * np.sin(lam), np.cos(lam)), np.arcsin(np.sin(eps) * np.sin(lam))
    ha = np.radians((280.46061837 + 360.98564736629 * d + lon) % 360) - ra
    f = np.radians(lat)
    el = np.arcsin(np.sin(f) * np.sin(dec) + np.cos(f) * np.cos(dec) * np.cos(ha))
    az = np.arctan2(-np.sin(ha), np.tan(dec) * np.cos(f) - np.sin(f) * np.cos(ha))
    return float(np.degrees(el)), float(np.degrees(az) % 360)


def clear_sky_dni(elevation: float) -> float:
    """Direct normal irradiance (W/m2), Meinel model."""
    if elevation <= 0:
        return 0.0
    am = 1 / (np.sin(np.radians(elevation)) + 0.50572 * (elevation + 6.07995) ** -1.6364)
    return 1353 * 0.7 ** (am ** 0.678)


def lit_area(voxels: NDArray, tree: NDArray, n_trees: int, elevation: float, azimuth: float, cell: float = 0.05) -> NDArray[np.float64]:
    """Area (m2, normal to the sun) of each tree that receives direct light. ``voxels``: east, north, up."""
    a, e = np.radians(azimuth), np.radians(elevation)
    sun = np.array([np.sin(a) * np.cos(e), np.cos(a) * np.cos(e), np.sin(e)])
    u = np.array([np.cos(a), -np.sin(a), 0.0])
    v = np.cross(sun, u)
    i, j, depth = np.floor(voxels @ u / cell).astype(np.int64), np.floor(voxels @ v / cell).astype(np.int64), voxels @ sun
    key = (i - i.min()) * (np.ptp(j) + 1) + (j - j.min())
    order = np.lexsort((-depth, key))
    first = order[np.r_[True, np.diff(key[order]) > 0]]  # voxel closest to the sun on each ray
    return np.bincount(tree[first], minlength=n_trees + 1)[1:] * cell ** 2


def daily_energy(voxels: NDArray, tree: NDArray, n_trees: int, day: datetime, lat: float, lon: float, step_min: int = 30) -> dict:
    hours, el, az, area = [], [], [], []
    for m in range(0, 24 * 60, step_min):
        e, a = sun_position(day.replace(hour=m // 60, minute=m % 60), lat, lon)
        if e > 3:
            hours.append(m / 60)
            el.append(e)
            az.append(a)
            area.append(lit_area(voxels, tree, n_trees, e, a))
    area = np.array(area)
    dni = np.array([clear_sky_dni(e) for e in el])
    return {'hours_utc': hours, 'elevation': np.round(el, 2).tolist(), 'azimuth': np.round(az, 2).tolist(),
            'lit_area': np.round(area, 3).tolist(), 'mj_day': np.round((area * dni[:, None]).sum(0) * step_min * 60 / 1e6, 2).tolist()}
