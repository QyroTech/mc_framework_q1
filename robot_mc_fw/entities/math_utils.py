# -*- coding: utf-8 -*-
"""
Pure math and physics utilities for the entities layer.
Zero external dependencies beyond numpy — no ROS2, no hardware.

Contains:
  - Quaternion operations (wxyz convention)
  - IMU state extraction helpers
  - Interpolation functions (smoothstep, cubic spline)
  - Low-pass filter
"""
import math

import numpy as np

from .types import ImuState


# ── Quaternion operations (wxyz convention) ──


def quat_mul(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=np.float32,
    )


def quat_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=np.float32)


def quat_normalize(q):
    norm = np.linalg.norm(q)
    if norm <= 0.0:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)
    return (q / norm).astype(np.float32)


def quat_rotate(q, vec):
    q = quat_normalize(q)
    vq = np.array([0.0, vec[0], vec[1], vec[2]], dtype=np.float32)
    return quat_mul(quat_mul(q, vq), quat_conj(q))[1:]


def pitch_offset_quaternion(q_wxyz, roll_offset, pitch_offset):
    half_roll = roll_offset * 0.5
    q_roll = np.array([np.cos(half_roll), np.sin(half_roll), 0.0, 0.0], dtype=np.float32)
    half_pitch = pitch_offset * 0.5
    q_pitch = np.array([np.cos(half_pitch), 0.0, np.sin(half_pitch), 0.0], dtype=np.float32)
    return quat_normalize(quat_mul(q_wxyz, quat_mul(q_roll, q_pitch)))


# ── IMU state extraction ──


def imu_quat_wxyz(imu: ImuState) -> np.ndarray:
    """Extract quaternion as [w, x, y, z] from ImuState."""
    return np.array(
        [imu.orientation[0], imu.orientation[1], imu.orientation[2], imu.orientation[3]],
        dtype=np.float32,
    )


def imu_angular_velocity(imu: ImuState) -> np.ndarray:
    """Extract angular velocity as [x, y, z] from ImuState."""
    return np.array(
        [imu.angular_velocity[0], imu.angular_velocity[1], imu.angular_velocity[2]],
        dtype=np.float32,
    )


def gravity_body_from_imu(imu: ImuState, roll_offset: float = 0.0, pitch_offset: float = 0.0) -> np.ndarray:
    """Extract gravity vector in body frame from IMU quaternion.

    Uses rotation matrix approach aligned with C++ RL runner:
    g_body = R_offset @ R_quat^T @ [0, 0, -1]
    """
    q = imu_quat_wxyz(imu)
    w, x, y, z = q[0], q[1], q[2], q[3]

    # Apply roll/pitch offset
    if roll_offset != 0.0 or pitch_offset != 0.0:
        cr, sr = math.cos(roll_offset), math.sin(roll_offset)
        cp, sp = math.cos(pitch_offset), math.sin(pitch_offset)
        R_offset = np.array([
            [cp, 0, sp],
            [sr * sp, cr, -sr * cp],
            [-cr * sp, sr, cr * cp],
        ], dtype=np.float32)
    else:
        R_offset = np.eye(3, dtype=np.float32)

    # Quaternion to rotation matrix
    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)

    # Gravity in world frame is [0, 0, -1], transform to body frame
    g_world = np.array([0.0, 0.0, -1.0], dtype=np.float32)
    g_body = R.T @ g_world
    g_body = R_offset @ g_body
    return g_body


# ── Interpolation functions ──


def smoothstep(value):
    """Hermite smoothstep: 3t^2 - 2t^3."""
    t = min(max(float(value), 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


def cubic_spline_pos(x0, v0, xf, vf, t, T):
    """Cubic spline interpolation with specified boundary velocities."""
    if T <= 1e-9:
        return xf
    if t >= T:
        return xf
    T2 = T * T
    T3 = T2 * T
    a = (vf * T - 2.0 * xf + v0 * T + 2.0 * x0) / T3
    b = (3.0 * xf - vf * T - 2.0 * v0 * T - 3.0 * x0) / T2
    return a * t * t * t + b * t * t + v0 * t + x0


# ── Low-pass filter ──


class LowPassFilter:
    """First-order IIR low-pass filter, matching C++ LowPassFilter."""

    def __init__(self, cutoff_freq, sample_time, init_value=0.0):
        rc = 1.0 / (2.0 * math.pi * cutoff_freq)
        self.alpha = sample_time / (rc + sample_time)
        self.y_prev = init_value

    def process(self, x):
        self.y_prev = self.alpha * x + (1.0 - self.alpha) * self.y_prev
        return self.y_prev

    def reset(self, value=0.0):
        self.y_prev = value
