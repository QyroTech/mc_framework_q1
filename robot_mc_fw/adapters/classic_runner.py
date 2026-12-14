# -*- coding: utf-8 -*-
"""
Classic runner adapter.
Maps to C++ src/adapters/classic_runner.cpp
"""
import numpy as np
import yaml
from ..entities.runner_base import RunnerBase
from ..entities.types import JointState, ImuState, MAX_JOINTS
from ..common.config_types import ClassicRunnerConfig


class ClassicRunner(RunnerBase):
    """
    Classic position control runner.
    Interpolates from current position to target position using smoothstep.
    """

    def __init__(self, publish_fn):
        super().__init__(publish_fn)
        self._config: ClassicRunnerConfig = None
        self._target_positions: np.ndarray = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._target_count: int = 0
        self._elapsed_time: float = 0.0
        self._duration: float = 2.0
        # Pre-allocated output arrays (reused each run())
        self._pos = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._kp = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._kd = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._effort = np.zeros(MAX_JOINTS, dtype=np.float64)

    def configure(self, config: ClassicRunnerConfig):
        """Configure classic runner."""
        self._config = config
        self._duration = config.phase_duration

    def init(self):
        """Initialize classic runner and load target positions from config file."""
        if not self._config or not self._config.cfg_path:
            print("[ClassicRunner] Warning: No config file specified")
            return

        # Load target positions from YAML
        try:
            with open(self._config.cfg_path, 'r') as f:
                data = yaml.safe_load(f)

            # Extract target positions
            positions = None
            if 'target_positions' in data:
                positions = data['target_positions']
            elif 'default_positions' in data:
                positions = data['default_positions']

            if positions is not None:
                n = min(len(positions), MAX_JOINTS)
                self._target_positions[:n] = positions[:n]
                self._target_count = n

            if 'duration' in data:
                self._duration = float(data['duration'])

            print(f"[ClassicRunner] Loaded {self._target_count} target positions, duration={self._duration}s")

        except Exception as e:
            print(f"[ClassicRunner] Error loading config: {e}")

    def pre_run_once(self, _js: JointState, _imu: ImuState):
        """Prepare for first run."""
        self._elapsed_time = 0.0

    def run(self, js: JointState, _imu: ImuState):
        """
        Interpolate from current to target position using smoothstep.
        Vectorized numpy — no per-joint Python loop.
        """
        if self._target_count == 0:
            return

        count = min(js.count, self._target_count)

        # Calculate interpolation ratio
        if self._elapsed_time >= self._duration:
            t_smooth = 1.0
        else:
            t = self._elapsed_time / self._duration
            # Smoothstep: 3t² - 2t³
            t_smooth = t * t * (3.0 - 2.0 * t)

        # Vectorized interpolation (no allocation — writes to pre-allocated arrays)
        current = js.position[:count]
        target = self._target_positions[:count]
        self._pos[:count] = current + (target - current) * t_smooth
        self._kp[:count] = self._config.kp if self._config else 50.0
        self._kd[:count] = self._config.kd if self._config else 1.0
        # effort already zeros

        # Publish command (pos, kp, kd, effort, count)
        self.publish(self._pos, self._kp, self._kd, self._effort, count)

        # Update elapsed time (500Hz control rate)
        self._elapsed_time += 0.002

    def exit_check(self) -> bool:
        """Check if runner should exit (when interpolation complete)."""
        return self._elapsed_time >= self._duration

    def after_exit(self):
        """Cleanup after exit."""
        self._elapsed_time = 0.0
