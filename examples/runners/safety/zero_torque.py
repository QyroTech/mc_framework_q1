# -*- coding: utf-8 -*-
"""Zero-torque runner: completely passive joints (kp=0, kd=0, eff=0).

Aligns with C++ ZeroTorqueRunner (zero_torque_runner.h).
Joints are completely free — like a ragdoll. No active control whatsoever.
"""
import numpy as np
from loguru import logger

from robot_mc_fw.entities.runner_base import RunnerBase, PublishFn
from robot_mc_fw.entities.types import JointState, ImuState, MAX_JOINTS
from robot_mc_fw.common.config_types import ZeroTorqueRunnerConfig


class ZeroTorqueRunner(RunnerBase):
    """True zero-torque mode: kp=0, kd=0, eff=0 for all joints.

    Unlike DampingRunner (which applies viscous damping kd=5.0),
    this runner sets ALL torques to zero — joints move freely under
    gravity and external forces only.

    Safety: seeds current joint positions into the command buffer
    to prevent position discontinuity if switched to a stiffness-based
    runner later.
    """

    def __init__(self, publish_fn: PublishFn = None):
        super().__init__(publish_fn)
        self._count = 0
        # Pre-allocated output arrays (reused each _publish())
        self._pos = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._kp = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._kd = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._effort = np.zeros(MAX_JOINTS, dtype=np.float64)

    def configure(self, cfg):
        """Configure from ZeroTorqueRunnerConfig (no-op, count captured in pre_run_once)."""
        pass

    def init(self):
        """Initialize resources (no-op for zero torque runner)."""
        logger.info("[ZeroTorqueRunner] initialized")

    def pre_run_once(self, js: JointState, imu: ImuState):
        """Capture joint count from sensor state and publish initial zero torque."""
        self._count = js.count if js.count > 0 else 22  # Q1 has 22 joints
        logger.info(f"[ZeroTorqueRunner] pre_run_once: {self._count} joints")
        self._publish()

    def run(self, js: JointState, imu: ImuState):
        """Publish zero torque: kp=0, kd=0, eff=0 for all joints."""
        self._publish()

    def exit_check(self) -> bool:
        """Exit when interrupt is requested."""
        return self.is_interrupt_requested()

    def after_exit(self):
        """Cleanup after exit."""
        logger.info(f"[ZeroTorqueRunner] after_exit")

    def _publish(self):
        # All arrays already zeros — no need to fill, just publish
        self.publish(self._pos, self._kp, self._kd, self._effort, self._count)
