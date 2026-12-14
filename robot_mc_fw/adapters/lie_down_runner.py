# -*- coding: utf-8 -*-
"""
Lie down runner adapter.
Maps to C++ src/adapters/lie_down_runner.cpp
"""
import numpy as np
import yaml
from ..entities.runner_base import RunnerBase
from ..entities.types import JointState, ImuState, CmdData, MAX_JOINTS
from ..common.config_types import LieDownRunnerConfig


class LieDownRunner(RunnerBase):
    """
    Lie down runner: two-phase runner for safe lying down.
    Phase 1: Interpolate to lying position
    Phase 2: Hold with damping
    """

    def __init__(self, publish_fn):
        super().__init__(publish_fn)
        self._config: LieDownRunnerConfig = None
        self._target_positions: np.ndarray = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._target_count: int = 0
        self._elapsed_time: float = 0.0
        self._phase1_duration: float = 2.0
        self._phase2_duration: float = 1.0
        self._phase: int = 1
        # Pre-allocated output arrays (reused each run())
        self._pos = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._kp = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._kd = np.zeros(MAX_JOINTS, dtype=np.float64)
        self._effort = np.zeros(MAX_JOINTS, dtype=np.float64)

    def configure(self, config: LieDownRunnerConfig):
        """Configure lie down runner."""
        self._config = config
        self._phase1_duration = config.interpolation_duration
        self._phase2_duration = config.damping_duration
        # If config has target_positions, use them directly
        if config.target_positions:
            n = min(len(config.target_positions), MAX_JOINTS)
            self._target_positions[:n] = config.target_positions[:n]
            self._target_count = n

    def init(self):
        """Initialize lie down runner and load target positions from config file."""
        if not self._config or not self._config.cfg_path:
            print("[LieDownRunner] Warning: No config file specified")
            return

        # Load target positions from YAML
        try:
            with open(self._config.cfg_path, 'r') as f:
                data = yaml.safe_load(f)

            # Extract lying positions
            positions = None
            if 'lying_positions' in data:
                positions = data['lying_positions']
            elif 'target_positions' in data:
                positions = data['target_positions']

            if positions is not None:
                n = min(len(positions), MAX_JOINTS)
                self._target_positions[:n] = positions[:n]
                self._target_count = n

            if 'interpolation_duration' in data:
                self._phase1_duration = float(data['interpolation_duration'])
            if 'damping_duration' in data:
                self._phase2_duration = float(data['damping_duration'])

            print(f"[LieDownRunner] Loaded {self._target_count} target positions")
            print(f"[LieDownRunner] Phase 1: {self._phase1_duration}s, Phase 2: {self._phase2_duration}s")

        except Exception as e:
            print(f"[LieDownRunner] Error loading config: {e}")

    def pre_run_once(self, js: JointState, imu: ImuState):
        """Prepare for first run."""
        self._elapsed_time = 0.0
        self._phase = 1

    def run(self, js: JointState, imu: ImuState):
        """
        Two-phase lie down (vectorized numpy — no per-joint Python loop):
        Phase 1: Interpolate to lying position
        Phase 2: Hold position with damping
        """
        if self._target_count == 0:
            return

        count = min(js.count, self._target_count)

        if self._phase == 1:
            # Phase 1: Interpolate to lying position
            if self._elapsed_time >= self._phase1_duration:
                t_smooth = 1.0
                self._phase = 2
            else:
                t = self._elapsed_time / self._phase1_duration
                # Smoothstep: 3t² - 2t³
                t_smooth = t * t * (3.0 - 2.0 * t)

            # Vectorized interpolation (no allocation)
            current = js.position[:count]
            target = self._target_positions[:count]
            self._pos[:count] = current + (target - current) * t_smooth
            self._kp[:count] = self._config.kp if self._config else 30.0
            self._kd[:count] = self._config.kd if self._config else 1.0
            # effort already zeros

        else:
            # Phase 2: Hold position with damping (no allocation)
            self._pos[:count] = self._target_positions[:count]
            self._kp[:count] = 0.0
            self._kd[:count] = self._config.damping_kd if self._config else 5.0
            # effort already zeros

        # Publish command (pos, kp, kd, effort, count)
        self.publish(self._pos, self._kp, self._kd, self._effort, count)

        # Update elapsed time (500Hz control rate)
        self._elapsed_time += 0.002

    def exit_check(self) -> bool:
        """Check if runner should exit (when both phases complete)."""
        total_duration = self._phase1_duration + self._phase2_duration
        return self._elapsed_time >= total_duration

    def after_exit(self):
        """Cleanup after exit."""
        self._elapsed_time = 0.0
        self._phase = 1
