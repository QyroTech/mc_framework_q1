# -*- coding: utf-8 -*-
"""
Runner base class - abstract interface for all action runners.
Maps to C++ include/entities/runner_base.h

Key changes from old runner.py:
- configure(cfg: RunnerConfigBase) - receives typed config
- pre_run_once(js, imu) - captures sensor state on transition
- run(js, imu) - periodic control loop with sensor data
- PublishFn callback - runner doesn't know about ROS2
- set_hal()/hal() - HAL injection
"""
from abc import ABC, abstractmethod
from typing import Callable, TYPE_CHECKING, Optional, Union

import numpy as np
from loguru import logger

from .types import JointState, ImuState

if TYPE_CHECKING:
    from ..common.hal_interface import HalInterface
    from ..common.config_types import RunnerConfigBase


# ── Publish callback type ──
# Runner calls this to publish joint commands.
# Signature: (position, kp, kd, effort, count)
# The actual implementation is provided by the control thread.
# Arrays can be numpy arrays or list-like.
PublishFn = Callable[
    [Union[np.ndarray, list], Union[np.ndarray, list],
     Union[np.ndarray, list], Union[np.ndarray, list], int],
    None
]


class RunnerConfigBase:
    """Base class for runner configurations.
    Entities layer defines the interface, concrete configs in common/config_types.py
    """
    cfg_path: str = ""  # Original YAML path (set by factory for extra config access)


class RunnerBase(ABC):
    """
    Abstract base class for all action runners.

    Lifecycle: configure → init → pre_run_once → [run × N] → exit_check → after_exit
    """

    def __init__(self, publish_fn: Optional[PublishFn] = None):
        self._name: str = ""
        self._interrupt_requested: bool = False
        self._hal: Optional["HalInterface"] = None
        self._publish_fn: Optional[PublishFn] = publish_fn
        self._request_action_fn: Optional[Callable[[str], None]] = None

    # ── Lifecycle methods (must be implemented by subclasses) ──

    @abstractmethod
    def configure(self, cfg: "RunnerConfigBase"):
        """Receive configuration. Called by factory before init()."""
        pass

    @abstractmethod
    def init(self):
        """Initialize resources (load models, allocate buffers, etc.).
        Called after configure()."""
        pass

    @abstractmethod
    def pre_run_once(self, js: JointState, imu: ImuState):
        """Called once immediately after action transition.
        Capture current sensor state (e.g., initial positions)."""
        pass

    @abstractmethod
    def run(self, js: JointState, imu: ImuState):
        """Periodic control loop. Called at slot period rate."""
        pass

    @abstractmethod
    def exit_check(self) -> bool:
        """Exit condition check. Return True if transition out is allowed."""
        pass

    @abstractmethod
    def after_exit(self):
        """Cleanup after runner stops executing due to action transition."""
        pass

    def reset_exit(self):
        """Reset internal exit state so the runner can continue executing.
        Called when a runner's exit_check returned True but the scheduler
        decides to keep it running (e.g., sequence end_action).
        Default: clear interrupt flag. Subclasses with extra exit state should override.
        """
        self._interrupt_requested = False

    # ── Optional lifecycle hooks ──

    def post_init(self):
        """Called after init() and set_hal(). Override for HAL-dependent init."""
        pass

    def enter_check(self) -> bool:
        """Entry check gate. Return True if transition to this runner is allowed."""
        return True

    def shutdown(self):
        """Final cleanup. Called when framework is shutting down."""
        pass

    # ── Interrupt mechanism ──

    def request_interrupt(self):
        """Scheduler calls this to request interrupt (e.g., safety stop)."""
        self._interrupt_requested = True

    def clear_interrupt(self):
        """Clear interrupt request. Called when runner re-enters."""
        self._interrupt_requested = False

    def is_interrupt_requested(self) -> bool:
        """Check if interrupt was requested."""
        return self._interrupt_requested

    # ── Name getters/setters ──

    def set_name(self, name: str):
        self._name = name

    def name(self) -> str:
        return self._name

    # ── HAL access (injected by scheduler) ──

    def set_hal(self, hal: "HalInterface"):
        self._hal = hal

    def hal(self) -> Optional["HalInterface"]:
        return self._hal

    # ── Publish helper ──

    def publish(self, pos, kp, kd, effort, count: int):
        """Helper to publish joint commands via the injected callback."""
        if self._publish_fn:
            self._publish_fn(pos, kp, kd, effort, count)
        else:
            logger.warning(f"Runner {self._name}: no publish_fn set, command dropped")

    # ── Action request ──

    def set_request_action_fn(self, fn: Callable[[str], None]):
        """Set the callback for requesting action transitions."""
        self._request_action_fn = fn

    def request_action(self, action_name: str):
        """Request a transition to another action via the injected callback."""
        if self._request_action_fn:
            self._request_action_fn(action_name)
        else:
            logger.warning(f"Runner {self._name}: no request_action_fn set")
