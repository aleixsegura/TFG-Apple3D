"""Ground layers for the viewer: what the 25 cm orthophoto cannot show from close up.

``ground.webp``  orthophoto without the tree tops and shadows painted on it, near the row
``mask.webp``    R vegetation from the infrared band, G shade under the canopy
``relief.webp``  row strip at 2.5 cm from the own scan: R height, G reflectance, B coverage
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from PIL import Image
from scipy.ndimage import (
    distance_transform_edt,
    gaussian_filter,
    grey_opening,
    label,
    map_coordinates,
    median_filter,
    minimum_filter1d,
)

CELL = 0.025
ACROSS = (-1.6, 5.6)   # metres from the row where the scan sees the ground
DEPTH = 0.12           # half range of the stored relief, metres


def remove_bumps(z: NDArray, step: float, width: float = 13, height: float = 1.2, area: float = 170) -> NDArray:
    """Flatten small sheds that the public classification took for ground."""
    base = grey_opening(z, size=round(width / step))
    lab, n = label(z - base > 0.25)
    out = z.copy()
    for i in range(1, n + 1):
        m = lab == i
        if m.sum() * step**2 < area and (z - base)[m].max() > height:
            out[m] = base[m]
    return out


def taper(z: NDArray, step: float, width: float = 25) -> tuple[NDArray, float]:
    """Bring the border to one height, so that the flat surroundings join without a step."""
    level = float(np.median(np.concatenate((z[0], z[-1], z[:, 0], z[:, -1]))))
    i, j = np.indices(z.shape)
    d = np.minimum.reduce((i, j, z.shape[0] - 1 - i, z.shape[1] - 1 - j)) * step / width
    w = np.clip(d, 0, 1)
    w = w * w * (3 - 2 * w)
    return level + (z - level) * w, level


def vegetation(infrared: NDArray) -> NDArray:
    """0 bare soil, 1 grass. The false-colour image carries near infrared in red and red in green."""
    i = infrared.astype(float)
    return np.clip(((i[..., 0] - i[..., 1]) / (i[..., 0] + i[..., 1] + 1) - 0.02) / 0.3, 0, 1)


def clean(img: NDArray, veg: NDArray, across: NDArray, direction: NDArray, px: float, reach: float = 18) -> tuple[NDArray, NDArray]:
    """Fill dark tree tops and shadows with the ground seen along the same alley."""
    lum = img.mean(-1)
    dark = lum < 0.93 * gaussian_filter(median_filter(lum, 21), 4)
    dark = gaussian_filter(dark.astype(float), 0.8) > 0.2
    # Blur along the row only: alleys and bare strips keep their edges.
    u = np.array([-direction[1], direction[0]])        # image rows go south
    t = np.arange(-9, 9.1, px) / px
    wt = np.exp(-0.5 * (t * px / 4) ** 2)
    i, j = np.indices(lum.shape)
    ok = (~dark).astype(float)

    def along(a: NDArray) -> NDArray:
        return sum(w * map_coordinates(a, (i + u[0] * k, j + u[1] * k), order=1, mode='nearest') for k, w in zip(t, wt))

    n = along(ok) + 1e-3
    layers = np.dstack((img.astype(float), veg))
    fill = np.dstack([along(layers[..., k] * ok) / n for k in range(4)])
    near = np.clip((reach - np.abs(across)) / 8, 0, 1)
    w = (gaussian_filter(dark.astype(float), 0.7) * near * np.clip(n / wt.sum() / 0.12, 0, 1))[..., None]
    out = layers * (1 - w) + fill * w
    return out[..., :3], out[..., 3]


def relief(rc: NDArray, z: NDArray, intensity: NDArray, length: float) -> NDArray:
    """RGB strip along the row: height above the local mean, reflectance and coverage."""
    w, h = round(length / CELL), round((ACROSS[1] - ACROSS[0]) / CELL)
    i, j = np.floor(rc[:, 0] / CELL).astype(int), np.floor((rc[:, 1] - ACROSS[0]) / CELL).astype(int)
    k = (i >= 0) & (i < w) & (j >= 0) & (j < h)
    c, z, q = (j * w + i)[k], z[k], np.log1p(intensity[k])
    low = np.full(w * h, np.inf)
    np.minimum.at(low, c, z)
    low = low.reshape(h, w)
    seen = np.isfinite(low)
    floor = minimum_filter1d(minimum_filter1d(np.where(seen, low, 1e9), 21, 0), 21, 1)
    seen &= low - floor < 0.3                           # trunks and low branches are not ground
    ground = z < np.where(seen, low, -np.inf).ravel()[c] + 0.05
    n = np.bincount(c[ground], minlength=w * h).reshape(h, w)
    seen &= n > 0
    refl = np.bincount(c[ground], q[ground], minlength=w * h).reshape(h, w) / np.maximum(n, 1)
    near = distance_transform_edt(~seen, return_distances=False, return_indices=True)
    low, refl = low[tuple(near)], refl[tuple(near)]
    low = gaussian_filter(median_filter(low, 3), 0.8)
    low -= gaussian_filter(low, 0.6 / CELL)
    # Reflectance falls with range and angle: compare each point with others at the same distance from the row.
    refl = gaussian_filter(median_filter(refl, 5), 1.5) - gaussian_filter(refl, (4, 120))
    cover = np.clip(gaussian_filter(seen.astype(float), 6) * 1.6 - 0.6, 0, 1)
    edge = np.minimum.reduce((np.arange(h)[:, None] * np.ones(w), (h - 1 - np.arange(h))[:, None] * np.ones(w),
                              np.arange(w) * np.ones((h, 1)), (w - 1 - np.arange(w)) * np.ones((h, 1)))) * CELL
    cover *= np.clip(edge / 0.6, 0, 1)
    return np.dstack((low / DEPTH * 0.5 + 0.5, refl / (4 * refl.std() + 1e-9) + 0.5, cover))


def save(a: NDArray, path: Path, **kw) -> None:
    Image.fromarray((np.clip(a, 0, 1) * 255).round().astype(np.uint8)).save(path, **kw)
