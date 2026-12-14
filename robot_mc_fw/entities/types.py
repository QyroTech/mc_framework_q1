# -*- coding: utf-8 -*-
"""
Domain types for the MC framework.
Maps to C++ include/entities/types.h

All sensor/command arrays use numpy for contiguous memory layout
and cache-friendly access patterns.
"""
from dataclasses import dataclass, field

import numpy as np

# ── Domain constants ──
MAX_JOINTS = 22
MAX_ACTION_NAME = 22


@dataclass
class JointState:
    """Sensor data: joint positions, velocities, efforts."""
    count: int = 0
    position: np.ndarray = field(default_factory=lambda: np.zeros(MAX_JOINTS, dtype=np.float64))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(MAX_JOINTS, dtype=np.float64))
    effort: np.ndarray = field(default_factory=lambda: np.zeros(MAX_JOINTS, dtype=np.float64))
    name: list = field(default_factory=lambda: [""] * MAX_JOINTS)
    timestamp_ns: int = 0


@dataclass
class ImuState:
    """Sensor data: IMU orientation and motion."""
    orientation: np.ndarray = field(default_factory=lambda: np.zeros(4, dtype=np.float64))  # w, x, y, z
    angular_velocity: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))  # x, y, z
    linear_acceleration: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))  # x, y, z
    timestamp_ns: int = 0


@dataclass
class CmdData:
    """Single-frame control command."""
    count: int = 0
    position: np.ndarray = field(default_factory=lambda: np.zeros(MAX_JOINTS, dtype=np.float64))
    kp: np.ndarray = field(default_factory=lambda: np.zeros(MAX_JOINTS, dtype=np.float64))
    kd: np.ndarray = field(default_factory=lambda: np.zeros(MAX_JOINTS, dtype=np.float64))
    effort: np.ndarray = field(default_factory=lambda: np.zeros(MAX_JOINTS, dtype=np.float64))
