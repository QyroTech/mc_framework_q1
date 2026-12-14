# -*- coding: utf-8 -*-
"""
Zero torque runner adapter.
Maps to C++ src/adapters/zero_torque_runner.cpp
"""
import numpy as np
from ..entities.runner_base import RunnerBase
from ..entities.types import JointState, ImuState, CmdData, MAX_JOINTS
from ..common.config_types import ZeroTorqueRunnerConfig


class ZeroTorqueRunner(RunnerBase):
    """
    Zero torque runner: publishes zero torques (kp=0, kd=0, effort=0).
    Allows joints to move freely, used as final shutdown state.
    """

    def __init__(self, publish_fn):
        super().__init__(publish_fn)
        self._config: ZeroTorqueRunnerConfig = None
        # Pre-allocated output arrays (reused each run())
        self._pos = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._kp = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._kd = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._effort = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._count = 0

    def configure(self, config: ZeroTorqueRunnerConfig):
        """Configure zero torque runner."""
        self._config = config

    def init(self):
        """Initialize zero torque runner."""
        print(f"[ZeroTorqueRunner] Initialized")

    def pre_run_once(self, js: JointState, imu: ImuState):
        """Prepare for first run."""
        self._count = js.count

    def run(self, js: JointState, imu: ImuState):
        """
        Publish zero torques for all joints (vectorized — no per-joint loop).
        """
        count = js.count
        self._count = count

        # All arrays already zeros — no need to fill
        # Just publish the pre-allocated arrays
        self.publish(self._pos, self._kp, self._kd, self._effort, count)

    def exit_check(self) -> bool:
        """Check if runner should exit."""
        return False

    def after_exit(self):
        """Cleanup after exit."""
        pass
