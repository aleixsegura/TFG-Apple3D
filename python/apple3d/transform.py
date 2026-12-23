"""Explicit rigid transforms.

Frames (all right-handed):
  lidar / imu : x forward, y left, z up (Fig. 13 of the thesis)
  world       : x easting, y northing, z up (EPSG:25831)

Yaw is mathematical (counter-clockwise from east). A compass heading (clockwise
from north) becomes ``90 - heading``. The thesis combined a clockwise heading
with a y-left sensor, which is a reflection (determinant -1): trees to the right
of the vehicle were placed on its left.
"""
from __future__ import annotations

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation


def heading_to_yaw(heading_deg: NDArray | float) -> NDArray:
    return 90.0 - np.asarray(heading_deg)


def world_from_body(roll: NDArray, pitch: NDArray, heading: NDArray) -> Rotation:
    """Body attitude in the world frame; angles in degrees, heading clockwise from north."""
    return Rotation.from_euler('ZYX', np.column_stack(
        np.broadcast_arrays(heading_to_yaw(heading), pitch, roll)), degrees=True)


def apply(rot: Rotation, trans: NDArray, xyz: NDArray, lever: NDArray | None = None) -> NDArray[np.float64]:
    """``T_world · R_body · T_lever``: rotate (point + lever arm) and add the antenna position."""
    p = np.asarray(xyz, np.float64)
    return rot.apply(p if lever is None else p + lever) + trans
