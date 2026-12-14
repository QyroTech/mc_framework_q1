# -*- coding: utf-8 -*-
"""Damping runner - provides passive damping control.

Migrated to clean architecture API:
- Inherits from entities.RunnerBase
- Uses PublishFn callback via self.publish()
- Sensor data injected via run(js, imu) parameters
"""
from loguru import logger

from robot_mc_fw.entities.runner_base import RunnerBase
from robot_mc_fw.entities.types import JointState, ImuState
from robot_mc_fw.common.config_types import DampingRunnerConfig


class DampingRunner(RunnerBase):
    """Passive damping control - applies damping forces to joints."""

    def __init__(self, publish_fn=None):
        super().__init__(publish_fn)
        self.joint_names = []
        self.damping_kd = 0.5

    def configure(self, cfg: DampingRunnerConfig):
        """Configure from DampingRunnerConfig."""
        self.joint_names = list(cfg.joints)
        self.damping_kd = cfg.damping_value
        logger.info(f"[DampingRunner] configured with {len(self.joint_names)} joints, kd={self.damping_kd}")

    def init(self):
        """Initialize resources (no-op for damping runner)."""
        logger.info(f"[DampingRunner] initialized")

    def pre_run_once(self, js: JointState, imu: ImuState):
        """Called once immediately before first run()."""
        logger.info(f"[DampingRunner] pre_run_once")

    def run(self, js: JointState, imu: ImuState):
        """Apply damping to all joints."""
        n = len(self.joint_names)
        # Zero position targets, zero stiffness, damping kd, zero effort
        self.publish(
            [0.0] * n,  # pos
            [0.0] * n,  # kp
            [self.damping_kd] * n,  # kd
            [0.0] * n,  # effort
            n
        )

    def exit_check(self) -> bool:
        """Always ready to exit."""
        return True

    def after_exit(self):
        """Cleanup after exit."""
        logger.info(f"[DampingRunner] after_exit")
