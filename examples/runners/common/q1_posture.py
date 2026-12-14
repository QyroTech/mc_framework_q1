# -*- coding: utf-8 -*-
import math
from typing import Tuple

import numpy as np

STANDING = "STANDING"
LYING_FACE_UP = "LYING_FACE_UP"
UNKNOWN = "UNKNOWN"


def gravity_from_quaternion(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """Match mc SecurityGuardQ1::GetGravityOrientation(w, x, y, z)."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0:
        return 0.0, 0.0, 0.0

    qx = x / norm
    qy = y / norm
    qz = z / norm
    qw = w / norm
    gx = 2.0 * (-qz * qx + qw * qy)
    gy = -2.0 * (qz * qy + qw * qx)
    gz = 1.0 - 2.0 * (qw * qw + qz * qz)
    return gx, gy, gz


def detect_q1_posture(imu_state, threshold: float = 0.7):
    quat = imu_state.orientation
    if isinstance(quat, (np.ndarray, list, tuple)):
        # Framework ImuState: orientation is [w, x, y, z]
        w, x, y, z = quat[0], quat[1], quat[2], quat[3]
    else:
        # Legacy ROS2 Quaternion message: orientation.x/.y/.z/.w
        x, y, z, w = quat.x, quat.y, quat.z, quat.w
    gx, gy, gz = gravity_from_quaternion(x, y, z, w)

    if gz < -threshold:
        posture = STANDING
    elif gx < -threshold:
        posture = LYING_FACE_UP
    else:
        posture = UNKNOWN

    return posture, gx, gy, gz
