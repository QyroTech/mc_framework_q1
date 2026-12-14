# -*- coding: utf-8 -*-
"""
Damping runner adapter.
Maps to C++ src/adapters/damping_runner.cpp
"""
import numpy as np
from ..entities.runner_base import RunnerBase
from ..entities.types import JointState, ImuState, CmdData, MAX_JOINTS
from ..common.config_types import DampingRunnerConfig


class DampingRunner(RunnerBase):
    """
    Damping runner: publishes zero positions with damping (kd) to slow down motion.
    Used as a safe fallback state.
    """

    def __init__(self, publish_fn):
        super().__init__(publish_fn)
        self._config: DampingRunnerConfig = None
        # Pre-allocated output arrays (reused each run())
        self._pos = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._kp = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._kd = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._effort = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._count = 0

    def configure(self, config: DampingRunnerConfig):
        """Configure damping runner."""
        self._config = config

    def init(self):
        """Initialize damping runner."""
        if self._config:
            print(f"[DampingRunner] Initialized with kd={self._config.kd}")

    def pre_run_once(self, js: JointState, imu: ImuState):
        """Prepare for first run."""
        self._count = js.count

    def run(self, js: JointState, imu: ImuState):
        """
        Publish zero positions with damping (vectorized — no per-joint loop).
        """
        if not self._config:
            return

        count = js.count
        self._count = count

        # Vectorized fill (no allocation — writes to pre-allocated arrays)
        self._pos[:count] = 0.0
        self._kp[:count] = 0.0
        self._kd[:count] = self._config.kd
        self._effort[:count] = 0.0

        # Publish command
        self.publish(self._pos, self._kp, self._kd, self._effort, count)

    def exit_check(self) -> bool:
        """Check if runner should exit."""
        return False

    def after_exit(self):
        """Cleanup after exit."""
        pass
