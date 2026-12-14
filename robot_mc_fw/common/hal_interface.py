# -*- coding: utf-8 -*-
"""
Hardware Abstraction Layer interface.
Maps to C++ include/common/hal_interface.h

Runner does not use HAL directly — it uses PublishFn callback.
Control thread and scheduler use HAL to read sensor data.
"""
from abc import ABC, abstractmethod
from typing import Callable, Optional

from .sensor_buffer import SensorBuffer


# Velocity command callback: (vx, vy, yaw_rate)
CmdVelCallback = Callable[[float, float, float], None]


class HalInterface(ABC):
    """Abstract HAL interface for hardware communication."""

    # ── Publish commands (publish thread calls at 500Hz) ──
    @abstractmethod
    def publish_command(
        self,
        pos: list,
        kp: list,
        kd: list,
        count: int,
        effort: list = None,
    ):
        """Publish joint position commands."""
        pass

    # ── Read sensors (comm thread writes, control thread reads) ──
    @abstractmethod
    def spin_once(self, timeout_sec: float = 0.0):
        """Process one round of communication callbacks."""
        pass

    @abstractmethod
    def wait_for_state(self, timeout_ms: int) -> bool:
        """Block until first sensor data arrives. Returns True on success."""
        pass

    # ── Sensor data access ──
    @abstractmethod
    def joint_state_buffer(self) -> SensorBuffer:
        """Get the joint state sensor buffer."""
        pass

    @abstractmethod
    def imu_state_buffer(self) -> SensorBuffer:
        """Get the IMU state sensor buffer."""
        pass

    # ── Topic names (for debugging) ──
    @abstractmethod
    def joint_command_topic(self) -> str:
        pass

    @abstractmethod
    def joint_state_topic(self) -> str:
        pass

    @abstractmethod
    def imu_topic(self) -> str:
        pass

    # ── Subscribe to velocity commands ──
    @abstractmethod
    def subscribe_cmd_vel(self, topic: str, cb: CmdVelCallback):
        """Subscribe to geometry_msgs/Twist on the given topic."""
        pass

    # ── Publish pause/resume (for dual-process handoff) ──
    def pause_command_publisher(self):
        """Pause joint command publishing (McCoreBridgeRunner uses this)."""
        pass

    def resume_command_publisher(self):
        """Resume paused joint command publishing."""
        pass

    def is_publish_paused(self) -> bool:
        """Check if publishing is currently paused."""
        return False
