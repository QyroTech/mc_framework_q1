# -*- coding: utf-8 -*-
import os

import numpy as np
from loguru import logger

from ..common.gravity_guard import GravityGuard
from ..common.array_utils import ensure_array
from ..common.quat_utils import (
    quat_mul, quat_conj, quat_normalize, quat_rotate,
    pitch_offset_quaternion, mc_gravity_orientation,
    imu_quat_wxyz, imu_angular_velocity
)
from ..common.onnx_utils import create_onnx_session
from ..common.pd_control import compute_pd_effort, transition_blend


class StandUpMimicPolicyBase:
    def __init__(self, cfg, joint_names, model_path, motion_name):
        self.cfg = cfg
        self.joint_names = list(joint_names)
        self.motion_name = motion_name
        self.n = len(self.joint_names)
        self.joint_index = {name: idx for idx, name in enumerate(self.joint_names)}
        self.default_pos = ensure_array("default_pos", cfg["default_pos"], self.n)
        self.kps = ensure_array("kps", cfg["kps"], self.n)
        self.kds = ensure_array("kds", cfg["kds"], self.n)
        self.action_scale = ensure_array("action_scale", cfg["action_scale"], self.n)
        self.dt = float(cfg.get("dt", 0.02))
        self.obs_clip = float(cfg.get("obs_clip", 18.0))
        self.action_clip = float(cfg.get("action_clip", 18.0))
        self.transition_window_duration = float(cfg.get("transition_window_duration", 0.4))
        self.imu_roll_offset = float(cfg.get("imu_roll_offset", 0.0))
        self.imu_pitch_offset = float(cfg.get("imu_pitch_offset", 0.0))
        self.last_action = np.zeros(self.n, dtype=np.float32)
        self.last_joint_cmd = self.default_pos.copy()
        self.last_target_pos = self.default_pos.copy()
        self.frame = 0
        guard_cfg = cfg.get("gravity_guard", {}) or {}
        self.gravity_guard = GravityGuard(
            guard_cfg.get("path", ""),
            guard_cfg.get("threshold_deg", 30.0),
            guard_cfg.get("count_threshold", 1),
            guard_cfg.get("enable", False),
        )
        self.gravity_guard_triggered = False

        self.session = create_onnx_session(model_path)
        self.input_name = self.session.get_inputs()[0].name

    def reset(self, last_joint_cmd):
        self.last_joint_cmd = np.array(last_joint_cmd, dtype=np.float32)
        self.last_target_pos = self.last_joint_cmd.copy()
        self.last_action = np.zeros(self.n, dtype=np.float32)
        self.frame = 0
        self.gravity_guard.reset()
        self.gravity_guard_triggered = False

    def check_gravity_guard(self, current_gravity):
        if self.gravity_guard.detect(current_gravity, self.frame):
            self.gravity_guard_triggered = True
            return True
        return False

    def _joint_pos_vel(self, joint_state):
        pos_map = {joint.name: float(joint.position) for joint in joint_state.joints}
        vel_map = {joint.name: float(getattr(joint, "velocity", 0.0)) for joint in joint_state.joints}
        missing = [name for name in self.joint_names if name not in pos_map]
        if missing:
            raise RuntimeError(f"Missing Q1 mimic joints in state feedback: {missing}")
        pos = np.array([pos_map[name] for name in self.joint_names], dtype=np.float32)
        vel = np.array([vel_map[name] for name in self.joint_names], dtype=np.float32)
        return pos, vel

    def _policy_target(self, action):
        return self._policy_target_at_frame(action, self.frame)

    def _policy_target_at_frame(self, action, frame):
        target = action * self.action_scale + self.default_pos
        elapsed_time = float(frame) * self.dt
        return transition_blend(
            self.last_joint_cmd,
            target,
            elapsed_time,
            self.transition_window_duration
        )

    def command_for_joint_order(self, command_joint_names, pos_map, vel_map):
        positions = []
        stiffness = []
        damping = []
        effort = []
        for joint_name in command_joint_names:
            idx = self.joint_index[joint_name]
            target = float(self.last_target_pos[idx])
            kp = float(self.kps[idx])
            kd = float(self.kds[idx])
            positions.append(target)
            stiffness.append(kp)
            damping.append(kd)
            effort.append(compute_pd_effort(
                target,
                pos_map.get(joint_name, 0.0),
                vel_map.get(joint_name, 0.0),
                kp, kd
            ))
        return positions, stiffness, damping, effort

    def is_finished(self):
        return self.frame >= self.total_frames - 1



class FaceUpOpensourceV2Policy(StandUpMimicPolicyBase):
    def __init__(self, cfg, joint_names, model_path, npz_path, motion_name="LYING_FACE_UP_GET_UP_OS"):
        super().__init__(cfg, joint_names, model_path, motion_name)
        data = np.load(npz_path)
        self.traj_joint_pos = data["joint_pos"].astype(np.float32)
        self.traj_joint_vel = data["joint_vel"].astype(np.float32)
        self.body_quat_w = data["body_quat_w"].astype(np.float32)
        if self.traj_joint_pos.ndim != 2 or self.traj_joint_vel.shape != self.traj_joint_pos.shape:
            raise RuntimeError("Invalid face-up NPZ joint_pos/joint_vel shapes")
        self.total_frames = self.traj_joint_pos.shape[0]

    def compute(self, joint_state, imu_state):
        current_pos, current_vel = self._joint_pos_vel(joint_state)
        q = pitch_offset_quaternion(imu_quat_wxyz(imu_state), self.imu_roll_offset, self.imu_pitch_offset)
        gravity = np.array([0.0, 0.0, -1.0], dtype=np.float32)
        proj_gravity = quat_rotate(quat_conj(q), gravity)
        if self.check_gravity_guard(proj_gravity):
            return self.last_target_pos

        if self.body_quat_w.ndim == 3:
            ref_body_quat = self.body_quat_w[self.frame, 0, :4]
        else:
            ref_body_quat = self.body_quat_w[self.frame, :4]
        ref_gravity = quat_rotate(quat_conj(ref_body_quat), gravity)

        q_off = pitch_offset_quaternion(np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32), self.imu_roll_offset, self.imu_pitch_offset)
        gyro = quat_rotate(q_off, imu_angular_velocity(imu_state)) * float(self.cfg.get("ang_vel_scale", 1.0))

        motion_pos = np.zeros(self.n, dtype=np.float32)
        motion_vel = np.zeros(self.n, dtype=np.float32)
        cols = min(self.n, self.traj_joint_pos.shape[1])
        motion_pos[:cols] = self.traj_joint_pos[self.frame, :cols]
        motion_vel[:cols] = self.traj_joint_vel[self.frame, :cols]

        obs = np.concatenate(
            [
                motion_pos,
                motion_vel,
                ref_gravity,
                proj_gravity,
                gyro,
                current_pos - self.default_pos,
                current_vel,
                self.last_action,
            ]
        ).astype(np.float32)

        if obs.shape[0] < 119:
            obs = np.pad(obs, (0, 119 - obs.shape[0]))
        obs = np.clip(obs[:119], -self.obs_clip, self.obs_clip).astype(np.float32)
        raw = self.session.run(None, {self.input_name: obs.reshape(1, -1)})[0][0]
        action = np.clip(raw.astype(np.float32), -self.action_clip, self.action_clip)

        self.last_action = action.copy()
        self.last_target_pos = self._policy_target(action).astype(np.float32)

        if self.frame < self.total_frames - 1:
            self.frame += 1
        return self.last_target_pos
