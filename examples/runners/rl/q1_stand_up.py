# -*- coding: utf-8 -*-
import os

from loguru import logger

from .q1_rl_base import Q1RlRunnerBase
from ..common.pd_control import compute_pd_effort
from ..common.trajectory_utils import cubic_spline_pos
from .q1_stand_up_mimic import FaceUpOpensourceV2Policy
from ..common.path_utils import ensure_absolute_path
from ..common.yaml_utils import load_yaml

class Q1StandUpPositionRunner(Q1RlRunnerBase):
    """Q1 stand-up runner: position-control phases, then mimic policy, then hold."""

    def __init__(self, publish_fn=None):
        super().__init__(publish_fn)
        self.mimic_policy = None
        self.first_phase_joint_pos = {}
        self.first_phase_duration = 2.0
        self.duration_to_default_pos = 3.0
        self.initial_pos = []
        self.second_phase_initial_pos = []
        self._second_phase_initialized = False
        self._mimic_initialized = False
        self._mimic_tick = 0
        self._mimic_update_interval = 1
        self._finished = False
        self._hold_start_step = None
        self._hold_duration = 1.0  # seconds — let PD damp velocity to ~0 before handoff
        self._last_command = None

    def configure(self, cfg=None):
        # Use cfg.cfg_path if available, otherwise fall back to self.cfg_path()
        cfg_path = None
        if cfg is not None:
            cfg_path = getattr(cfg, 'cfg_path', None)
        if not cfg_path:
            cfg_path = self.cfg_path()
        if not cfg_path:
            raise RuntimeError("Q1StandUpPositionRunner requires cfg_path")

        cfg_path = os.path.abspath(cfg_path)
        yaml_cfg = load_yaml(cfg_path)
        base_cfg = yaml_cfg.get("BaseConfig", {})
        stand_cfg = yaml_cfg.get("StandUpConfig", {})

        self.dt = float(base_cfg.get("dt", self.dt))
        self.joint_names = list(base_cfg.get("action_seq", base_cfg.get("seq", [])))
        self.default_pos = [float(v) for v in stand_cfg.get("default_pos", [])]
        self.kps = [float(v) for v in stand_cfg.get("kps", [])]
        self.kds = [float(v) for v in stand_cfg.get("kds", [])]
        self.first_phase_duration = float(stand_cfg.get("first_phase_duration", self.first_phase_duration))
        self.duration_to_default_pos = float(stand_cfg.get("duration_to_default_pos", self.duration_to_default_pos))
        mimic_cfg = stand_cfg.get("mimic", {})

        self.first_phase_joint_pos = {
            item["name"]: float(item["position"])
            for item in stand_cfg.get("first_phase_joint_pos", [])
            if "name" in item and "position" in item
        }

        self._validate_config()
        self.joint_index = {name: idx for idx, name in enumerate(self.joint_names)}
        self._configure_mimic_policy(mimic_cfg, os.path.dirname(cfg_path))

    def _validate_config(self):
        n = len(self.joint_names)
        if n == 0:
            raise RuntimeError("Q1StandUpPositionRunner action_seq is empty")
        if len(self.default_pos) != n:
            raise RuntimeError(f"default_pos length {len(self.default_pos)} does not match action_seq length {n}")
        if len(self.kps) != n:
            raise RuntimeError(f"kps length {len(self.kps)} does not match action_seq length {n}")
        if len(self.kds) != n:
            raise RuntimeError(f"kds length {len(self.kds)} does not match action_seq length {n}")

    def _configure_mimic_policy(self, mimic_cfg, base_dir):
        face_up_cfg = dict(mimic_cfg.get("face_up", {}))
        if not face_up_cfg:
            return

        self._resolve_gravity_guard_cfg(base_dir, face_up_cfg)
        model_path = ensure_absolute_path(base_dir, face_up_cfg.get("model_path", ""))
        npz_path = ensure_absolute_path(base_dir, face_up_cfg.get("trajectory_path", ""))
        self.mimic_policy = FaceUpOpensourceV2Policy(
            face_up_cfg,
            self.joint_names,
            model_path,
            npz_path,
        )

    def _resolve_gravity_guard_cfg(self, base_dir, cfg):
        guard_cfg = dict(cfg.get("gravity_guard", {}) or {})
        if guard_cfg.get("path"):
            guard_cfg["path"] = ensure_absolute_path(base_dir, guard_cfg["path"])
        cfg["gravity_guard"] = guard_cfg

    def init(self):
        super().init()
        # ONNX session already loaded by parent if model_path was set
        logger.info(f"[RUNNER] rl_q1_stand_up initialized with {len(self.joint_names)} joints")

    def enter_check(self):
        # No ROS2 executor spin needed in clean architecture — comm_thread handles it
        return True

    def pre_run_once(self, js, imu):
        # Build position map from injected JointState
        pos_map = self._js_to_pos_map(js)
        missing = [name for name in self.joint_names if name not in pos_map]
        if missing:
            raise RuntimeError(f"Missing Q1 stand-up joints in state feedback: {missing}")

        # Build command_joint_names in HAL order
        self.command_joint_names = [
            js.name[i] for i in range(js.count)
            if js.name[i] in self.joint_index
        ]
        if len(self.command_joint_names) != len(self.joint_names):
            raise RuntimeError("Failed to build HAL-order command joint list for Q1 stand-up")

        self.initial_pos = [float(pos_map[name]) for name in self.joint_names]
        self.second_phase_initial_pos = list(self.initial_pos)
        self._second_phase_initialized = False
        self._mimic_initialized = False
        self._mimic_tick = 0
        self._mimic_update_interval = 1
        self.step = 0
        self._finished = False
        self._hold_start_step = None
        self._last_command = None
        logger.info("[RUNNER] rl_q1_stand_up entering position-control phases")

    def run(self, js, imu):
        if not self._first_phase_finished():
            self._run_first_phase(js)
            return

        if not self._second_phase_initialized:
            self._capture_second_phase_initial_state(js)
            self._second_phase_initialized = True

        if not self._second_phase_finished():
            self._run_second_phase(js)
            return

        if not self._mimic_initialized:
            self._initialize_mimic_phase(js)
            self._mimic_initialized = True

        if self.mimic_policy is not None and not self.mimic_policy.is_finished():
            self._run_mimic_phase(js, imu)
            return

        # Hold phase — wait for velocity to decay before handoff
        if self._hold_start_step is None:
            self._hold_start_step = self.step
            logger.warning(f"[STAND_UP] === HOLD PHASE START — step={self.step}, "
                         f"will hold for {self._hold_duration:.1f}s ===")

        hold_elapsed = (self.step - self._hold_start_step) * self.dt
        if hold_elapsed < self._hold_duration:
            self._publish_hold_default(js)
            self.step += 1
            return

        # Hold complete — signal finished
        self._finished = True
        self._publish_hold_default(js)
        self.step += 1

    def _capture_second_phase_initial_state(self, js):
        pos_map = self._js_to_pos_map(js)
        self.second_phase_initial_pos = [
            float(pos_map.get(name, self.initial_pos[idx]))
            for idx, name in enumerate(self.joint_names)
        ]

    def _get_state_maps(self, js):
        """Get joint state as position and velocity dictionaries from injected JointState."""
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
        if self.mimic_policy is None:
            logger.error("[RUNNER] rl_q1_stand_up mimic policy not configured; holding default pose")
            return

        last_joint_cmd = self._mimic_last_joint_cmd_from_previous_command(js, self.mimic_policy)
        self.mimic_policy.reset(last_joint_cmd)
        self._mimic_tick = 0
        self._mimic_update_interval = max(1, int(round(float(self.mimic_policy.dt) / max(float(self.dt), 1e-6))))
        logger.info(f"[RUNNER] rl_q1_stand_up entering mimic phase: motion={self.mimic_policy.motion_name}")

    def _run_mimic_phase(self, js, imu):
        if self._mimic_tick % self._mimic_update_interval == 0:
            self.mimic_policy.compute(js, imu)
            if self.mimic_policy.gravity_guard_triggered:
                self._request_gravity_guard_action()
        self._mimic_tick += 1
        self._publish_mimic_hold(js)

    def _request_gravity_guard_action(self):
        guard_cfg = {}
        if self.mimic_policy is not None:
            guard_cfg = self.mimic_policy.cfg.get("gravity_guard", {}) or {}
        target_action = str(guard_cfg.get("target_action", "DAMPING_DEFAULT"))
        logger.warning(
            f"[RUNNER] rl_q1_stand_up gravity guard triggered, requesting {target_action}"
        )
        self.request_action(target_action)

    def _publish_mimic_hold(self, js):
        pos_map, vel_map = self._get_state_maps(js)
        target_pos, stiffness, damping, effort = self.mimic_policy.command_for_joint_order(
            self.command_joint_names,
            pos_map,
            vel_map,
        )
        self._publish_command(target_pos, stiffness, damping, effort)

    def _run_first_phase(self, js):
        t = self.step * self.dt
        pos_map, vel_map = self._get_state_maps(js)
        target_pos = []
        stiffness = []
        damping = []
        effort = []
        for joint_name in self.command_joint_names:
            idx = self.joint_index[joint_name]
            if joint_name in self.first_phase_joint_pos:
                target = cubic_spline_pos(
                    self.initial_pos[idx],
                    0.0,
                    self.first_phase_joint_pos[joint_name],
                    0.0,
                    t,
                    self.first_phase_duration,
                )
                target_pos.append(target)
                stiffness.append(self.kps[idx])
                damping.append(self.kds[idx])
            else:
                target = 0.0
                target_pos.append(target)
                stiffness.append(0.0)
                damping.append(0.0)
            effort.append(compute_pd_effort(
                target,
                pos_map.get(joint_name, 0.0),
                vel_map.get(joint_name, 0.0),
                self.kps[idx],
                self.kds[idx]
            ))

        self._publish_command(target_pos, stiffness, damping, effort)
        self.step += 1

    def _run_second_phase(self, js):
        t = self.step * self.dt - self.first_phase_duration
        pos_map, vel_map = self._get_state_maps(js)
        target_pos = []
        stiffness = []
        damping = []
        effort = []
        for joint_name in self.command_joint_names:
            idx = self.joint_index[joint_name]
            target = cubic_spline_pos(
                self.second_phase_initial_pos[idx],
                0.0,
                self.default_pos[idx],
                0.0,
                t,
                self.duration_to_default_pos,
            )
            target_pos.append(target)
            stiffness.append(self.kps[idx])
            damping.append(self.kds[idx])
            effort.append(compute_pd_effort(
                target,
                pos_map.get(joint_name, 0.0),
                vel_map.get(joint_name, 0.0),
                self.kps[idx],
                self.kds[idx]
            ))
        self._publish_command(target_pos, stiffness, damping, effort)
        self.step += 1

    def _publish_hold_default(self, js):
        pos_map, vel_map = self._get_state_maps(js)
        target_pos = []
        stiffness = []
        damping = []
        effort = []
        for joint_name in self.command_joint_names:
            idx = self.joint_index[joint_name]
            target = self.default_pos[idx]
            target_pos.append(target)
            stiffness.append(self.kps[idx])
            damping.append(self.kds[idx])
            effort.append(compute_pd_effort(
                target,
                pos_map.get(joint_name, 0.0),
                vel_map.get(joint_name, 0.0),
                self.kps[idx],
                self.kds[idx]
            ))
        self._publish_command(target_pos, stiffness, damping, effort)

    def _publish_command(self, target_pos, stiffness, damping, effort):
        """Publish via clean architecture PublishFn callback."""
        self.publish(
            list(target_pos),
            list(stiffness),
            list(damping),
            list(effort),
            len(target_pos),
        )
        self._last_command = {
            "joint_names": list(self.command_joint_names),
            "positions": [float(v) for v in target_pos],
            "stiffness": [float(v) for v in stiffness],
            "damping": [float(v) for v in damping],
            "effort": [float(v) for v in effort],
        }

    def _mimic_last_joint_cmd_from_previous_command(self, js, policy):
        pos_map, vel_map = self._get_state_maps(js)
        if not self._last_command:
            return policy.default_pos.copy()

        last_joint_cmd = policy.default_pos.copy()

        for joint_name, effort in zip(self._last_command["joint_names"], self._last_command["effort"]):
            idx = policy.joint_index.get(joint_name)
            if idx is None:
                continue
            kp = float(policy.kps[idx])
            if abs(kp) <= 1e-6:
                continue
            kd = float(policy.kds[idx])
            pos = pos_map.get(joint_name, float(policy.default_pos[idx]))
            vel = vel_map.get(joint_name, 0.0)
            last_joint_cmd[idx] = (float(effort) + vel * kd) / kp + pos

        return last_joint_cmd

    def _first_phase_finished(self):
        return self.step * self.dt >= self.first_phase_duration

    def _second_phase_finished(self):
        return self.step * self.dt - self.first_phase_duration >= self.duration_to_default_pos

    def exit_check(self):
        # In clean architecture, gravity guard uses request_action() instead of action_ctx
        return self._finished
