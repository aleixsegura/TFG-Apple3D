"""Per-point acquisition time inside a sweep.

The export only keeps one timestamp per sweep, but the sensor spins clockwise at
a constant rate starting at its rear (azimuth 180 deg), so the azimuth of each
point gives its time within the revolution.
"""
from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

SWEEP_PERIOD = 0.05  # s (OS0-128 at 20 Hz)


def sweep_fraction(xyz: NDArray) -> NDArray[np.float64]:
    """0 at the start of the revolution, 0.5 straight ahead, 1 at the end."""
    return np.mod(np.pi - np.arctan2(xyz[:, 1], xyz[:, 0]), 2 * np.pi) / (2 * np.pi)


def point_times(sweep_stamp: NDArray, xyz: NDArray, latency: float, period: float = SWEEP_PERIOD) -> NDArray[np.float64]:
    """Time of each point. ``latency`` is how late the stamp is with respect to mid-sweep."""
    return sweep_stamp - latency + (sweep_fraction(xyz) - 0.5) * period
