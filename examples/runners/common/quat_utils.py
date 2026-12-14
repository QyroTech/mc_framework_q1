# -*- coding: utf-8 -*-
"""Quaternion utility functions for RL runners.

Consolidated from q1_stand_up_mimic.py and q1_walk_run.py.
"""
import math

import numpy as np


def quat_mul(q1, q2):
    """Quaternion multiplication (Hamilton product)."""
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
    """Quaternion conjugate."""
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=np.float32)


def quat_normalize(q):
    """Normalize quaternion to unit length."""
    norm = np.linalg.norm(q)
    if norm <= 0.0:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)
    return (q / norm).astype(np.float32)


def quat_rotate(q, v):
    """Rotate 3D vector v by quaternion q."""
    q = quat_normalize(q)
    vq = np.array([0.0, v[0], v[1], v[2]], dtype=np.float32)
    return quat_mul(quat_mul(q, vq), quat_conj(q))[1:]


def pitch_offset_quaternion(q_wxyz, roll_offset, pitch_offset):
    """Apply roll/pitch offset to quaternion."""
    half_roll = roll_offset * 0.5
    q_roll = np.array([np.cos(half_roll), np.sin(half_roll), 0.0, 0.0], dtype=np.float32)
    half_pitch = pitch_offset * 0.5
    q_pitch = np.array([np.cos(half_pitch), 0.0, np.sin(half_pitch), 0.0], dtype=np.float32)
    return quat_normalize(quat_mul(q_wxyz, quat_mul(q_roll, q_pitch)))


def mc_gravity_orientation(q_wxyz):
    """Compute gravity direction in body frame from quaternion."""
    qw, qx, qy, qz = quat_normalize(q_wxyz)
    return np.array(
        [
            2.0 * (-qz * qx + qw * qy),
            -2.0 * (qz * qy + qw * qx),
            1.0 - 2.0 * (qw * qw + qz * qz),
        ],
        dtype=np.float32,
    )


def quat_to_euler_xyz(q_wxyz):
    """Convert quaternion (w, x, y, z) to Euler angles (roll, pitch, yaw)."""
    w, x, y, z = q_wxyz
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return np.array([roll, pitch, yaw], dtype=np.float32)


def imu_quat_wxyz(imu_state):
    """Extract quaternion (w, x, y, z) from IMU state.

    Supports clean architecture ImuState (numpy arrays) and
    legacy ROS2 message objects (orientation.w, orientation.x, etc.).
    """
    # Clean architecture: ImuState.orientation is a numpy array or list [w, x, y, z]
    if hasattr(imu_state, 'orientation'):
        orient = imu_state.orientation
        if isinstance(orient, np.ndarray) or isinstance(orient, (list, tuple)):
            return np.array(orient[:4], dtype=np.float32)
        # Legacy ROS2 message: imu_state.orientation.w
        if hasattr(orient, 'w'):
            return np.array(
                [orient.w, orient.x, orient.y, orient.z],
                dtype=np.float32,
            )

    # Fallback: treat as array-like
    return np.array(imu_state[:4], dtype=np.float32)


def imu_angular_velocity(imu_state):
    """Extract angular velocity (x, y, z) from IMU state.

    Supports clean architecture ImuState (numpy arrays) and
    legacy ROS2 message objects (angular_velocity.x, etc.).
    """
    # Clean architecture: ImuState.angular_velocity is a numpy array or list [x, y, z]
    if hasattr(imu_state, 'angular_velocity'):
        gyro = imu_state.angular_velocity
        if isinstance(gyro, np.ndarray) or isinstance(gyro, (list, tuple)):
            return np.array(gyro[:3], dtype=np.float32)
        # Legacy ROS2 message: imu_state.angular_velocity.x
        if hasattr(gyro, 'x'):
            return np.array(
                [gyro.x, gyro.y, gyro.z],
                dtype=np.float32,
            )

    # Fallback: treat as array-like
    return np.array(imu_state[4:7], dtype=np.float32)
