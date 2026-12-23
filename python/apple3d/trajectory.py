"""Continuous vehicle pose from RTK-GNSS positions and IMU attitude."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from .io import Gnss, Imu
from .transform import world_from_body

RATE = 100.0  # Hz of the resampled trajectory


@dataclass
class Trajectory:
    t: NDArray[np.float64]
    pos: NDArray[np.float64]
    roll: NDArray[np.float64]
    pitch: NDArray[np.float64]
    heading: NDArray[np.float64]  # degrees clockwise from north, unwrapped
    speed: NDArray[np.float64]
    heading_correction: NDArray[np.float64]

    def at(self, t: NDArray) -> tuple[Rotation, NDArray[np.float64]]:
        f = lambda v: np.interp(t, self.t, v)
        return (world_from_body(f(self.roll), f(self.pitch), f(self.heading)),
                np.column_stack([f(self.pos[:, i]) for i in range(3)]))


def build(gnss: Gnss, imu: Imu, window: float = 10.0, min_speed: float = 0.4, gnss_latency: float = 0.0) -> Trajectory:
    """Fuse the relative IMU yaw with the GNSS course.

    The IMU yaw is precise in the short term but has an arbitrary, drifting
    origin; the GNSS course is absolute but noisy and undefined at rest. The
    correction is their difference, averaged with a Gaussian ``window`` (s) and
    weighted by speed so stops do not contribute. It replaces the single offset
    for the whole track.
    """
    tg = gnss.t - gnss_latency
    t = np.arange(max(tg[0], imu.t[0]), min(tg[-1], imu.t[-1]), 1 / RATE)
    pos = CubicSpline(tg, gnss.enu)(t)
    smooth = gaussian_filter1d(pos, 0.5 * RATE, axis=0, mode='nearest')
    vel = np.gradient(smooth, t, axis=0)
    speed = np.hypot(vel[:, 0], vel[:, 1])
    course = np.degrees(np.arctan2(vel[:, 0], vel[:, 1]))

    f = lambda i: np.interp(t, imu.t, imu.rpy[:, i])
    yaw = np.interp(t, imu.t, np.degrees(np.unwrap(np.radians(imu.rpy[:, 2]))))
    diff = np.radians(course - yaw)
    w = np.where(speed > min_speed, speed ** 2, 0.0) + 1e-9
    g = lambda v: gaussian_filter1d(v, window * RATE, mode='nearest', truncate=8)
    corr = np.degrees(np.unwrap(np.arctan2(g(w * np.sin(diff)), g(w * np.cos(diff)))))
    return Trajectory(t, pos, f(0), f(1), yaw + corr, speed, corr)
