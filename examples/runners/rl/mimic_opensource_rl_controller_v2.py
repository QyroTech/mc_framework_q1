# -*- coding: utf-8 -*-
"""Unified MimicOpensource V2 RL Controller for Python.

Aligns with C++ MimicOpensourceV2RLController. Single runner handles all
MimicOpensource-type actions (stand_up, lie_down, etc.) with motion parameters
injected from action_setting.yaml via RunnerBase.

Lifecycle:
  configure() → load shared YAML (BaseConfig + StandUpConfig)
  init() → create ONNX session from model_path()
  pre_run_once() → load NPZ trajectory, bumpless transfer, first-frame inference
  run() → 500Hz control loop with 50Hz decimated inference
  exit_check() → policy finished or gravity guard triggered

Migrated to clean architecture API:
- Inherits from Q1RlRunnerBase (which inherits entities.RunnerBase)
- Uses PublishFn callback via self.publish()
- Sensor data injected via run(js, imu) parameters
"""

import os
import time

import numpy as np
from loguru import logger

from .q1_rl_base import Q1RlRunnerBase
from ..common.array_utils import ensure_array
from ..common.quat_utils import (
    quat_conj, quat_rotate,
    pitch_offset_quaternion, imu_quat_wxyz, imu_angular_velocity
)
from ..common.gravity_guard import GravityGuard
from ..common.path_utils import ensure_absolute_path
from ..common.yaml_utils import load_yaml


class MimicOpensourceV2RLController(Q1RlRunnerBase):
    """Unified MimicOpensource V2 runner. Motion parameters (motion_name,
    model_path, trajectory_path) are injected from action_setting.yaml via
    RunnerBase setters before configure() is called.
    """

    OBS_DIM = 119  # 22+22+3+3+3+22+22+22
    N_JOINTS = 22

    def __init__(self, publish_fn=None):
        super().__init__(publish_fn)
        # Resolved paths (set in configure)
        self._model_path = ""
        self._trajectory_path = ""
        self._motion_name = ""

        # Trajectory data
        self.traj_joint_pos = None
        self.traj_joint_vel = None
        self.body_quat_w = None
        self.total_frames = 0

        # Policy state
        self.last_action = None
        self.last_joint_cmd = None
        self.last_target_pos = None
        self.frame = 0
        self.policy_ready = False

        # Mimic parameters
        self.dof_vel_scale = 0.05
        self.ang_vel_scale = 1.0
        self.transition_window_duration = 0.4
        self.transition_frames = 1
        self.trajectory_dt = 0.02

        # Gravity guard
        self.gravity_guard = None
        self.gravity_guard_triggered = False

        # Inference decimation
        self._mimic_tick = 0
        self._mimic_update_interval = 1
        self._finished = False

        # Homing (single phase: initial_pos → default_pos via cubic spline)
        self.duration_to_default_pos = 3.0
        self.skip_homing = False
        self.initial_pos = []
        self._mimic_initialized = False
        self._last_command = None
        self.step = 0

        # Pre-allocated buffers (zero-alloc obs build + vectorized PD)
        self._obs_buffer = None
        self._gravity_vec = None
        self._hal_policy_indices = None
        self._hal_kps = None
        self._hal_kds = None
        self._pub_target = None
        self._pub_stiffness = None
        self._pub_damping = None
        self._pub_effort = None

    def configure(self, cfg=None):
        """Load shared YAML config and extract motion parameters."""
        cfg_path = None
        if cfg is not None:
            cfg_path = getattr(cfg, 'cfg_path', None)
            # Motion parameters injected by RunnerFactory from SlotDef
            self._motion_name = getattr(cfg, 'motion_name', '') or ''
            model_path = getattr(cfg, 'onnx_model_path', '') or ''
            trajectory_path = getattr(cfg, 'trajectory_path', '') or ''
            if model_path:
                self._model_path = model_path
            if trajectory_path:
                self._trajectory_path = trajectory_path
        if not cfg_path:
            raise RuntimeError("MimicOpensourceV2RLController requires cfg_path")

        if not self._model_path or not self._trajectory_path:
            raise RuntimeError(
                f"MimicOpensourceV2RLController requires model_path and trajectory_path "
                f"(got model={self._model_path!r}, traj={self._trajectory_path!r})"
            )

        logger.info(
            f"[MimicV2] configure: action={self.name()}, motion={self._motion_name}, "
            f"model={self._model_path}, traj={self._trajectory_path}"
        )

        # Resolve paths relative to config directory
        cfg_dir = os.path.dirname(os.path.abspath(cfg_path))
        self._model_path = ensure_absolute_path(cfg_dir, self._model_path)
        self._trajectory_path = ensure_absolute_path(cfg_dir, self._trajectory_path)

        # Load shared config YAML
        yaml_cfg = load_yaml(os.path.abspath(cfg_path))
        base_cfg = yaml_cfg.get("BaseConfig", {})
        stand_cfg = yaml_cfg.get("StandUpConfig", {})

        self.dt = float(base_cfg.get("dt", 0.01))
        self.joint_names = list(base_cfg.get("action_seq", base_cfg.get("seq", [])))
        self.action_nums = len(self.joint_names)

        if self.action_nums != self.N_JOINTS:
            raise RuntimeError(
                f"MimicOpensourceV2RLController requires {self.N_JOINTS} joints, "
                f"got {self.action_nums}"
            )

        # Global action_scale from BaseConfig
        action_scale = ensure_array(
            "action_scale", base_cfg.get("action_scale", []), self.action_nums
        )

        # StandUpConfig parameters
        self.duration_to_default_pos = float(stand_cfg.get("duration_to_default_pos", self.duration_to_default_pos))
        # Read skip_homing from config, but force False for stand-up action.
        self.skip_homing = bool(stand_cfg.get("skip_homing", False))
        _name_lower = self.name().lower()
        _motion_lower = self._motion_name.lower()
        if "stand_up" in _name_lower or "get_up" in _motion_lower:
            self.skip_homing = False  # Stand-up always runs homing phase

        self.default_pos = ensure_array(
            "default_pos", stand_cfg.get("default_pos", []), self.action_nums
        )
        self.kps = ensure_array("kps", stand_cfg.get("kps", []), self.action_nums)
        self.kds = ensure_array("kds", stand_cfg.get("kds", []), self.action_nums)

        # Mimic-specific parameters from StandUpConfig.mimic.face_up
        mimic_cfg = stand_cfg.get("mimic", {}).get("face_up", {})
        self.trajectory_dt = float(mimic_cfg.get("dt", 0.02))
        self.obs_clip = float(mimic_cfg.get("obs_clip", 100.0))
        self.action_clip = float(mimic_cfg.get("action_clip", 100.0))
        self.dof_vel_scale = float(mimic_cfg.get("dof_vel_scale", 0.05))
        self.ang_vel_scale = float(mimic_cfg.get("ang_vel_scale", 1.0))
        self.transition_window_duration = float(
            mimic_cfg.get("transition_window_duration", 0.4)
        )
        self.imu_roll_offset = float(mimic_cfg.get("imu_roll_offset", 0.0))
        self.imu_pitch_offset = float(mimic_cfg.get("imu_pitch_offset", 0.0))

        # Override with mimic-specific action_scale/default_pos/kps/kds if present
        if "action_scale" in mimic_cfg:
            action_scale = ensure_array(
                "action_scale", mimic_cfg["action_scale"], self.action_nums
            )
        if "default_pos" in mimic_cfg:
            self.default_pos = ensure_array(
                "default_pos", mimic_cfg["default_pos"], self.action_nums
            )
        if "kps" in mimic_cfg:
            self.kps = ensure_array("kps", mimic_cfg["kps"], self.action_nums)
        if "kds" in mimic_cfg:
            self.kds = ensure_array("kds", mimic_cfg["kds"], self.action_nums)

        self.action_scale = action_scale
        self.transition_frames = max(
            1, int(round(self.transition_window_duration / self.trajectory_dt))
        )

        # Gravity guard
        guard_cfg = mimic_cfg.get("gravity_guard", {}) or {}
        guard_path = guard_cfg.get("path", "")
        if guard_path:
            guard_path = ensure_absolute_path(cfg_dir, guard_path)
        self.gravity_guard = GravityGuard(
            guard_path,
            guard_cfg.get("threshold_deg", 30.0),
            guard_cfg.get("count_threshold", 1),
            guard_cfg.get("enable", False),
        )

        self.joint_index = {name: idx for idx, name in enumerate(self.joint_names)}

        logger.info(
            f"[MimicV2] config: joints={self.action_nums}, "
            f"action_scale={self.action_scale.size}, "
            f"transition_frames={self.transition_frames}"
        )

    def init(self):
        """Create ONNX session."""
        super().init()
        logger.info("[MimicV2] loading ONNX model...")
        self.init_onnx_session(self._model_path)
        logger.info("[MimicV2] ONNX session created")

    def enter_check(self):
        # No ROS2 executor spin needed in clean architecture — comm_thread handles it
        return True

    def pre_run_once(self, js, imu):
        """Load trajectory, bumpless transfer, first-frame inference."""
        if js.count == 0:
            raise RuntimeError("MimicOpensourceV2RLController requires joint state")

        # Load NPZ trajectory
        logger.info(f"[MimicV2] loading trajectory: {self._trajectory_path}")
        data = np.load(self._trajectory_path)
        self.traj_joint_pos = data["joint_pos"].astype(np.float32)
        self.body_quat_w = data["body_quat_w"].astype(np.float32)

        # joint_vel: load or compute from joint_pos differences
        if "joint_vel" in data and data["joint_vel"].shape == self.traj_joint_pos.shape:
            self.traj_joint_vel = data["joint_vel"].astype(np.float32)
            logger.info("[MimicV2] NPZ joint_vel loaded")
        else:
            logger.info("[MimicV2] NPZ joint_vel not found, computing from joint_pos")
            self.traj_joint_vel = np.zeros_like(self.traj_joint_pos)
            inv_dt = 1.0 / self.trajectory_dt
            self.traj_joint_vel[1:] = (
                self.traj_joint_pos[1:] - self.traj_joint_pos[:-1]
            ) * inv_dt

        if self.traj_joint_pos.ndim != 2:
            raise RuntimeError("Invalid NPZ joint_pos shape")
        self.total_frames = self.traj_joint_pos.shape[0]
        logger.info(f"[MimicV2] trajectory loaded: {self.total_frames} frames")

        # Build command joint names (HAL order)
        pos_map = self._js_to_pos_map(js)
        missing = [name for name in self.joint_names if name not in pos_map]
        if missing:
            raise RuntimeError(f"Missing joints in state feedback: {missing}")

        self.command_joint_names = [
            js.name[i] for i in range(js.count) if js.name[i] in self.joint_index
        ]
        if len(self.command_joint_names) != self.action_nums:
            raise RuntimeError("Failed to build HAL-order command joint list")

        # Build HAL→policy index map and pre-allocate buffers for zero-alloc hot paths
        self._hal_policy_indices = np.array(
            [self.joint_index[name] for name in self.command_joint_names],
            dtype=np.intp,
        )
        self._hal_kps = self.kps[self._hal_policy_indices].copy()
        self._hal_kds = self.kds[self._hal_policy_indices].copy()
        self._pub_target = np.zeros(self.action_nums, dtype=np.float32)
        self._pub_stiffness = np.zeros(self.action_nums, dtype=np.float32)
        self._pub_damping = np.zeros(self.action_nums, dtype=np.float32)
        self._pub_effort = np.zeros(self.action_nums, dtype=np.float32)
        self._obs_buffer = np.zeros(self.OBS_DIM, dtype=np.float32)
        self._gravity_vec = np.array([0.0, 0.0, -1.0], dtype=np.float32)

        # Extract current joint state for homing initialization
        self.initial_pos = [float(pos_map[name]) for name in self.joint_names]
        self._mimic_initialized = False
        self.step = 0
        # Initialize _last_command with current state so skip_homing paths
        # have a valid blend anchor in _initialize_mimic_phase
        self._last_command = {
            "joint_names": list(self.command_joint_names),
            "effort": [0.0] * self.action_nums,
        }

        # Bumpless transfer: initialize last_joint_cmd from PD equivalent position
        current_pos = np.array(self.initial_pos, dtype=np.float32)
        current_vel = np.array([
            float(js.velocity[i]) if i < len(js.velocity) else 0.0
            for i in range(js.count)
            if js.name[i] in self.joint_index
        ], dtype=np.float32)

        self.last_joint_cmd = np.zeros(self.action_nums, dtype=np.float32)
        for i in range(self.action_nums):
            kp = float(self.kps[i])
            kd = float(self.kds[i])
            if kp > 0.0:
                self.last_joint_cmd[i] = current_vel[i] * kd / kp + current_pos[i]
            else:
                self.last_joint_cmd[i] = current_pos[i]
        logger.debug("[MimicV2] bumpless transfer: last_joint_cmd initialized")

        # Initialize buffers
        self.last_action = np.zeros(self.action_nums, dtype=np.float32)
        self.last_target_pos = self.last_joint_cmd.copy()
        self.frame = 0
        self._mimic_tick = 0
        self._mimic_update_interval = max(
            1, int(round(self.trajectory_dt / max(self.dt, 1e-6)))
        )
        self.gravity_guard.reset()
        self.gravity_guard_triggered = False
        self._finished = False

        # First-frame inference (warmup)
        obs = self._build_observation(current_pos, current_vel, imu, 0)
        raw = self.session.run(None, {self.input_name: obs.reshape(1, -1)})[0][0]
        if len(raw) >= self.action_nums:
            for i in range(self.action_nums):
                if not np.isfinite(raw[i]):
                    logger.error(f"[MimicV2] first-frame: non-finite output at [{i}]")
                    return
            self.last_action.fill(0.0)
            logger.info("[MimicV2] first-frame inference done (warmup)")
        else:
            logger.warning("[MimicV2] first-frame inference missed, keeping init_cmd")

        self.policy_ready = True
        logger.info("[MimicV2] pre_run_once complete, policy ready; entering homing phases")

    def run(self, js, imu):
        """500Hz control loop with homing phase then 50Hz decimated inference."""
        # Phase 1: Homing (initial_pos → default_pos via cubic spline)
        if not self.skip_homing and not self._homing_finished():
            self._run_homing(js)
            return

        # Phase 2: Initialize mimic phase once
        if not self._mimic_initialized:
            self._initialize_mimic_phase(js)
            self._mimic_initialized = True

        # Phase 3: Mimic policy inference with decimation
        if self._mimic_tick % self._mimic_update_interval == 0:
            if not self.policy_ready or self.frame >= self.total_frames - 1:
                self._finished = True
                return

            current_pos, current_vel = self._joint_pos_vel(js)
            self._compute_policy(current_pos, current_vel, imu)

            if self.gravity_guard_triggered:
                self._request_gravity_guard_action()

        self._mimic_tick += 1

        # Publish command at 500Hz
        self._publish_mimic_hold(js)

    def _homing_finished(self):
        return self.step * self.dt >= self.duration_to_default_pos

    def _get_state_maps(self, js):
        """Get current joint state as (pos_map, vel_map) dicts."""
        pos_map = {}
        vel_map = {}
        for i in range(js.count):
            name = js.name[i]
            pos_map[name] = float(js.position[i])
            vel_map[name] = float(js.velocity[i]) if i < len(js.velocity) else 0.0
        return pos_map, vel_map

    @staticmethod
    def _js_to_pos_map(js):
        """Convert JointState to position dict."""
        return {js.name[i]: float(js.position[i]) for i in range(js.count)}

    def _initialize_mimic_phase(self, js):
        self._mimic_tick = 0

        # Back-compute blend anchor from last published PD command.
        pos_map, vel_map = self._get_state_maps(js)
        if self._last_command and pos_map:
            last_joint_cmd = np.array(self.default_pos, dtype=np.float32).copy()
            for joint_name, effort in zip(
                self._last_command["joint_names"],
                self._last_command["effort"],
            ):
                idx = self.joint_index.get(joint_name)
                if idx is None:
                    continue
                kp = float(self.kps[idx])
                if abs(kp) <= 1e-6:
                    continue
                kd = float(self.kds[idx])
                pos = pos_map.get(joint_name, float(self.default_pos[idx]))
                vel = vel_map.get(joint_name, 0.0)
                last_joint_cmd[idx] = (float(effort) + vel * kd) / kp + pos
            self.last_joint_cmd = last_joint_cmd
            self.last_target_pos = last_joint_cmd.copy()
            logger.info(
                f"[MimicV2] homing→mimic: back-computed blend anchor "
                f"(motion={self._motion_name})"
            )
        else:
            # Fallback: use actual joint positions (e.g. skip_homing case)
            if pos_map:
                actual = np.array(
                    [pos_map.get(n, float(self.default_pos[i]))
                     for i, n in enumerate(self.joint_names)],
                    dtype=np.float32,
                )
                self.last_joint_cmd = actual.copy()
                self.last_target_pos = actual.copy()
            logger.warning(
                "[MimicV2] no last command tracked, falling back to actual joint pos"
            )

        # Reset last_action to zeros
        self.last_action = np.zeros(self.action_nums, dtype=np.float32)

    def _run_homing(self, js):
        """Move all joints from initial_pos to default_pos using cubic spline.

        Vectorized: computes all 22 joint targets and PD efforts in bulk
        instead of a Python for-loop per joint.
        """
        t = self.step * self.dt
        pos_map, vel_map = self._get_state_maps(js)

        # Cubic spline interpolation (vectorized)
        if self.duration_to_default_pos <= 0.0:
            target_pos_hal = self.default_pos[self._hal_policy_indices]
        else:
            tau = max(0.0, min(t, self.duration_to_default_pos))
            initial_hal = np.array(self.initial_pos, dtype=np.float32)[self._hal_policy_indices]
            default_hal = self.default_pos[self._hal_policy_indices]
            d2 = self.duration_to_default_pos * self.duration_to_default_pos
            d3 = d2 * self.duration_to_default_pos
            dp = default_hal - initial_hal
            a2 = (3.0 * dp / d2)
            a3 = (-2.0 * dp / d3)
            target_pos_hal = initial_hal + a2 * tau * tau + a3 * tau * tau * tau

        # Gather current state in HAL order
        cur_pos_hal = np.array(
            [pos_map.get(n, 0.0) for n in self.command_joint_names], dtype=np.float32
        )
        cur_vel_hal = np.array(
            [vel_map.get(n, 0.0) for n in self.command_joint_names], dtype=np.float32
        )

        # Vectorized PD: effort = (target - current) * kp - vel * kd
        effort_hal = (target_pos_hal - cur_pos_hal) * self._hal_kps - cur_vel_hal * self._hal_kds

        # Track spline target so mimic transition blend starts from correct position
        self.last_target_pos = np.zeros(self.action_nums, dtype=np.float32)
        self.last_target_pos[self._hal_policy_indices] = target_pos_hal
        self.last_joint_cmd = self.last_target_pos.copy()

        self.publish(
            target_pos_hal.tolist(),
            self._hal_kps.tolist(),
            self._hal_kds.tolist(),
            effort_hal.tolist(),
            self.action_nums,
        )
        # Track last published command for back-computed blend anchor at mimic init
        self._last_command = {
            "joint_names": list(self.command_joint_names),
            "effort": effort_hal.tolist(),
        }
        self.step += 1

    def _compute_policy(self, current_pos, current_vel, imu):
        """Build observation, run inference, update target position."""
        obs = self._build_observation(current_pos, current_vel, imu, self.frame)

        # ONNX inference
        raw = self.session.run(None, {self.input_name: obs.reshape(1, -1)})[0][0]
        if len(raw) < self.action_nums:
            logger.error(f"[MimicV2] inference output size {len(raw)} < {self.action_nums}")
            return
        for i in range(self.action_nums):
            if not np.isfinite(raw[i]):
                logger.error(f"[MimicV2] non-finite output at [{i}]: {raw[i]}")
                return

        # Clip action
        action = np.clip(raw[: self.action_nums].astype(np.float32),
                         -self.action_clip, self.action_clip)
        self.last_action = action.copy()

        # Transition window blending
        ratio = min(self.frame / float(self.transition_frames), 1.0)
        model_target = action * self.action_scale + self.default_pos
        self.last_target_pos = (
            (1.0 - ratio) * self.last_joint_cmd + ratio * model_target
        ).astype(np.float32)

        # Advance frame
        self.frame = min(self.frame + 1, self.total_frames - 1)

    def _build_observation(self, pos, vel, imu, frame):
        """Build 119-dim observation vector matching C++ implementation.

        Layout:
          motion_pos(22) + motion_vel(22) + ref_gravity(3) + gravity(3)
          + imu_omega(3) + dof_pos(22) + dof_vel(22) + actions(22) = 119

        Zero-allocation: writes directly into pre-allocated _obs_buffer.
        """
        obs = self._obs_buffer

        # IMU quaternion with offset
        q_imu = pitch_offset_quaternion(
            imu_quat_wxyz(imu), self.imu_roll_offset, self.imu_pitch_offset
        )
        proj_gravity = quat_rotate(quat_conj(q_imu), self._gravity_vec)

        # Check gravity guard
        if self.gravity_guard.detect(proj_gravity, frame):
            self.gravity_guard_triggered = True

        # IMU angular velocity (only offset quaternion, no IMU attitude)
        q_off = pitch_offset_quaternion(
            np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32),
            self.imu_roll_offset,
            self.imu_pitch_offset,
        )
        gyro = quat_rotate(q_off, imu_angular_velocity(imu)) * self.ang_vel_scale

        # Reference trajectory gravity
        fr = min(frame, self.total_frames - 1)
        if self.body_quat_w.ndim == 3:
            ref_body_quat = self.body_quat_w[fr, 0, :4]
        else:
            ref_body_quat = self.body_quat_w[fr, :4]
        ref_gravity = quat_rotate(quat_conj(ref_body_quat), self._gravity_vec)

        # Motion reference (position and velocity from NPZ)
        cols = min(self.action_nums, self.traj_joint_pos.shape[1])
        obs[:cols] = self.traj_joint_pos[fr, :cols]
        obs[22:22 + cols] = self.traj_joint_vel[fr, :cols]
        if cols < self.action_nums:
            obs[cols:22] = 0.0
            obs[22 + cols:44] = 0.0

        # ref_gravity(3) + proj_gravity(3) + gyro(3)
        obs[44:47] = ref_gravity
        obs[47:50] = proj_gravity
        obs[50:53] = gyro

        # dof_pos = pos - default_pos (joint position error)
        np.subtract(pos, self.default_pos, out=obs[53:75])

        # dof_vel
        obs[75:97] = vel

        # actions
        obs[97:119] = self.last_action

        # Clip observation
        np.clip(obs, -self.obs_clip, self.obs_clip, out=obs)
        return obs

    def _publish_mimic_hold(self, js):
        """Publish last_target_pos as PD command.

        Vectorized: computes all 22 PD efforts in a single numpy operation
        instead of a Python for-loop per joint.
        """
        pos_map, vel_map = self._get_state_maps(js)

        # Gather current state in HAL order
        cur_pos = np.array(
            [pos_map.get(n, 0.0) for n in self.command_joint_names], dtype=np.float32
        )
        cur_vel = np.array(
            [vel_map.get(n, 0.0) for n in self.command_joint_names], dtype=np.float32
        )

        # Target positions in HAL order (via pre-computed policy→HAL index map)
        target = self.last_target_pos[self._hal_policy_indices]

        # Vectorized PD: effort = (target - current) * kp - vel * kd
        effort = (target - cur_pos) * self._hal_kps - cur_vel * self._hal_kds

        self.publish(
            target.tolist(),
            self._hal_kps.tolist(),
            self._hal_kds.tolist(),
            effort.tolist(),
            self.action_nums,
        )

    def _request_gravity_guard_action(self):
        """Request transition to gravity guard target action."""
        guard_cfg = {}
        if self.gravity_guard:
            guard_cfg = {"target_action": "DAMPING_DEFAULT"}
        target_action = str(guard_cfg.get("target_action", "DAMPING_DEFAULT"))
        logger.warning(
            f"[MimicV2] gravity guard triggered, requesting {target_action}"
        )
        self.request_action(target_action)

    def exit_check(self):
        # In clean architecture, gravity guard uses request_action() instead of action_ctx
        return self._finished

    def after_exit(self):
        """Clean up state after action transition."""
        self.policy_ready = False
        self.frame = 0
        self._finished = False
