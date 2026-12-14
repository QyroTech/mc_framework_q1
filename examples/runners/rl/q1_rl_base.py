# -*- coding: utf-8 -*-
"""Base class for Q1 RL policy runners.

Migrated to clean architecture API:
- Inherits from entities.RunnerBase (ABC with run(js, imu))
- Uses PublishFn callback via self.publish()
- JointState uses indexed arrays (name[i], position[i], velocity[i])
- No self.robot or action_ctx singletons
"""
import numpy as np
from loguru import logger

from robot_mc_fw.entities.runner_base import RunnerBase
from ..common.onnx_utils import create_onnx_session
from ..common.pd_control import compute_pd_effort, transition_blend


class Q1RlRunnerBase(RunnerBase):
    """Base class for Q1 RL policy runners.

    Provides shared infrastructure for:
    - ONNX session creation and management
    - Joint state extraction from indexed-array JointState
    - PD control command publishing via PublishFn callback
    - Common attributes (default_pos, action_scale, transition_window_duration, etc.)

    Subclasses should:
    - Call super().__init__(publish_fn) in __init__
    - Call super().init() in init() if overriding
    - Implement configure(cfg), pre_run_once(js, imu), run(js, imu)
    - Implement policy-specific observation building and action processing
    """

    def __init__(self, publish_fn=None):
        super().__init__(publish_fn)

        # Joint configuration
        self.joint_names = []
        self.command_joint_names = []
        self.joint_index = {}

        # Timing
        self.dt = 0.01
        self.step = 0

        # Policy parameters
        self.action_nums = 0
        self.action_scale = None
        self.default_pos = None
        self.kps = None
        self.kds = None
        self.obs_clip = 18.0
        self.action_clip = 18.0
        self.transition_window_duration = 0.2
        self.imu_roll_offset = 0.0
        self.imu_pitch_offset = 0.0

        # State tracking
        self.last_action = None
        self.pre_target_pos = None
        self.policy_target_pos = None
        self.target_pos = None

        # ONNX session
        self.session = None
        self.input_name = ""

    def init(self):
        """Initialize base resources.

        Subclasses should call super().init() first, then perform
        model-specific initialization.
        """
        # No singleton dependencies — ONNX and joint config set in configure()
        pass

    def init_onnx_session(self, model_path):
        """Create ONNX inference session using the shared factory.

        Args:
            model_path: Absolute path to .onnx model file

        Returns:
            InferenceSession with standard single-threaded configuration
        """
        self.session = create_onnx_session(model_path)
        self.input_name = self.session.get_inputs()[0].name
        return self.session

    @staticmethod
    def _state_to_maps(js):
        """Build pos_map and vel_map from indexed-array JointState.

        Args:
            js: JointState with name[i], position[i], velocity[i], count

        Returns:
            (pos_map, vel_map) — dicts mapping joint_name → value
        """
        pos_map = {}
        vel_map = {}
        for i in range(js.count):
            name = js.name[i]
            pos_map[name] = float(js.position[i])
            vel_map[name] = float(js.velocity[i]) if i < len(js.velocity) else 0.0
        return pos_map, vel_map

    def _joint_pos_vel(self, js):
        """Extract joint positions and velocities for configured joint_names.

        Args:
            js: JointState (indexed arrays: name[i], position[i], velocity[i])

        Returns:
            (positions, velocities) as numpy float32 arrays ordered by self.joint_names

        Raises:
            RuntimeError: If any configured joint is missing from the state
        """
        pos_map, vel_map = self._state_to_maps(js)
        pos = np.array([pos_map[name] for name in self.joint_names], dtype=np.float32)
        vel = np.array([vel_map.get(name, 0.0) for name in self.joint_names], dtype=np.float32)
        return pos, vel

    def _publish_pd(self, pos_map, vel_map, index_map=None):
        """Publish PD control commands for command_joint_names.

        Computes effort = (target_pos - current_pos) * kp - current_vel * kd
        for each joint in self.command_joint_names.

        Args:
            pos_map: dict mapping joint_name -> current_position
            vel_map: dict mapping joint_name -> current_velocity
            index_map: dict mapping joint_name -> index into target_pos/kps/kds arrays.
                       Defaults to self.joint_index if None.
        """
        if index_map is None:
            index_map = self.joint_index

        target = []
        stiffness = []
        damping = []
        effort = []
        for joint_name in self.command_joint_names:
            idx = index_map[joint_name]
            target_pos = float(self.target_pos[idx])
            kp = float(self.kps[idx])
            kd = float(self.kds[idx])
            target.append(target_pos)
            stiffness.append(kp)
            damping.append(kd)
            effort.append(compute_pd_effort(
                target_pos,
                pos_map.get(joint_name, 0.0),
                vel_map.get(joint_name, 0.0),
                kp, kd
            ))
        self.publish(target, stiffness, damping, effort, len(target))

    def compute_transition_ratio(self, step_or_elapsed, duration=None):
        """Compute transition blending ratio.

        Args:
            step_or_elapsed: Current step count or elapsed time in seconds
            duration: Transition window duration in seconds.
                      If None, uses self.transition_window_duration.

        Returns:
            Blending ratio in [0.0, 1.0]
        """
        if duration is None:
            duration = self.transition_window_duration
        return min(1.0, step_or_elapsed * self.dt / max(duration, 1e-6))

    def apply_transition_blend(self, ratio):
        """Blend pre_target_pos toward policy_target_pos using the given ratio.

        Sets self.target_pos = (1 - ratio) * pre_target_pos + ratio * policy_target_pos.
        """
        self.target_pos = (
            (1.0 - ratio) * self.pre_target_pos + ratio * self.policy_target_pos
        ).astype(np.float32)
