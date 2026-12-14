# -*- coding: utf-8 -*-
"""Q1 position-control stand-up runner.

Ported from C++ StandDefault controller. Implements three entry modes:
- PASSIVE_DEFAULT: two-phase (shoulder spread + cubic spline to default pose)
- STORE_DEFAULT: CSV trajectory playback (fold to default)
- OTHER: single-phase cubic spline to default pose

Migrated to clean architecture API:
- Inherits from entities.RunnerBase
- Uses PublishFn callback via self.publish()
- Sensor data injected via run(js, imu) parameters
"""

import csv
import os

from loguru import logger

from robot_mc_fw.entities.runner_base import RunnerBase, PublishFn
from robot_mc_fw.entities.types import JointState, ImuState
from robot_mc_fw.common.config_types import ClassicRunnerConfig
from ..common.pd_control import compute_pd_effort
from ..common.trajectory_utils import cubic_spline_pos
from ..common.yaml_utils import load_yaml


# Entry mode constants (matching C++ ActionToStandDefault enum)
ENTRY_OTHER = "OTHER"
ENTRY_PASSIVE_DEFAULT = "PASSIVE_DEFAULT"
ENTRY_STORE_DEFAULT = "STORE_DEFAULT"


class Q1StandDefaultRunner(RunnerBase):
    """Q1 position-control stand-up runner."""

    def __init__(self, publish_fn: PublishFn = None):
        super().__init__(publish_fn)

        # Config parameters
        self.step_time = 0.01
        self.duration_time = 3.0
        self.phase_duration_time = 2.0
        self.joint_names = []
        self.phase_joint_pos = {}  # {joint_name: target_position}
        self.default_pos = []
        self.kps = []
        self.kds = []
        self.traj_fold2default_path = ""

        # Runtime state
        self.joint_index = {}
        self.command_joint_names = []
        self.entry_mode = ENTRY_OTHER
        self.initial_pos = []
        self.phase_initial_pos = []  # Captured after PhaseRun completes
        self.phase_started = False
        self.phase_finished = False
        self.final_started = False
        self._final_start_step = 0
        self.finished = False
        self.step = 0

        # CSV trajectory state (for STORE_DEFAULT)
        self.traj_data = []
        self.traj_index = 0

    def configure(self, cfg):
        """Configure from ClassicRunnerConfig or raw config with cfg_path."""
        cfg_path = None
        if cfg is not None:
            cfg_path = getattr(cfg, 'cfg_path', None)
        if not cfg_path:
            raise RuntimeError("Q1StandDefaultRunner requires cfg_path")

        cfg_path = os.path.abspath(cfg_path)
        yaml_cfg = load_yaml(cfg_path)

        self.step_time = float(yaml_cfg.get("step_time", self.step_time))
        self.duration_time = float(yaml_cfg.get("duration_time", self.duration_time))
        self.phase_duration_time = float(yaml_cfg.get("phase_duration_time", self.phase_duration_time))
        self.joint_names = list(yaml_cfg.get("action_seq", []))
        self.default_pos = [float(v) for v in yaml_cfg.get("default_pos", [])]
        self.kps = [float(v) for v in yaml_cfg.get("kps", [])]
        self.kds = [float(v) for v in yaml_cfg.get("kds", [])]

        # Parse phase_joint_pos: list of {name, position} dicts
        phase_items = yaml_cfg.get("phase_joint_pos", [])
        self.phase_joint_pos = {
            item["name"]: float(item["position"])
            for item in phase_items
            if "name" in item and "position" in item
        }

        # CSV trajectory path (optional, for STORE_DEFAULT entry)
        self.traj_fold2default_path = yaml_cfg.get("traj_fold2default_path", "")
        if self.traj_fold2default_path:
            base_dir = os.path.dirname(cfg_path)
            self.traj_fold2default_path = os.path.join(base_dir, self.traj_fold2default_path)

        self._validate_config()
        self.joint_index = {name: idx for idx, name in enumerate(self.joint_names)}
        logger.info(f"[Q1StandDefaultRunner] configured: {len(self.joint_names)} joints")

    def _validate_config(self):
        n = len(self.joint_names)
        if n == 0:
            raise RuntimeError("Q1StandDefaultRunner action_seq is empty")
        if len(self.default_pos) != n:
            raise RuntimeError(
                f"default_pos length {len(self.default_pos)} != action_seq length {n}"
            )
        if len(self.kps) != n:
            raise RuntimeError(f"kps length {len(self.kps)} != action_seq length {n}")
        if len(self.kds) != n:
            raise RuntimeError(f"kds length {len(self.kds)} != action_seq length {n}")

    def init(self):
        """Initialize resources (no-op in clean architecture)."""
        logger.info(f"[Q1StandDefaultRunner] initialized")

    def enter_check(self):
        """Determine entry mode based on action name.

        Mirrors C++ StandDefault::EnterCheck():
        - PASSIVE_DEFAULT → two-phase (shoulder spread + stand up)
        - STORE_DEFAULT → CSV trajectory playback
        - OTHER → single-phase cubic spline to default pose
        """
        # In clean architecture, action name is set by scheduler via set_name()
        action_name = self.name()

        if action_name == "PASSIVE_DEFAULT":
            self.entry_mode = ENTRY_PASSIVE_DEFAULT
            logger.info("[RUNNER] q1_stand_default: entry mode PASSIVE_DEFAULT (two-phase)")
        elif action_name == "STORE_DEFAULT":
            self.entry_mode = ENTRY_STORE_DEFAULT
            logger.info("[RUNNER] q1_stand_default: entry mode STORE_DEFAULT (CSV trajectory)")
        else:
            self.entry_mode = ENTRY_OTHER
            logger.info(f"[RUNNER] q1_stand_default: entry mode OTHER (action={action_name})")

        # For STORE_DEFAULT, validate CSV path
        if self.entry_mode == ENTRY_STORE_DEFAULT:
            if not self.traj_fold2default_path or not os.path.exists(self.traj_fold2default_path):
                logger.error(
                    f"[RUNNER] q1_stand_default: CSV trajectory not found: "
                    f"{self.traj_fold2default_path}"
                )
                return False

        return True

    def pre_run_once(self, js: JointState, imu: ImuState):
        """Capture initial joint state and reset runtime flags."""
        if js.count == 0:
            raise RuntimeError("Q1StandDefaultRunner requires joint state")

        pos_map = {js.name[i]: js.position[i] for i in range(js.count)}
        missing = [name for name in self.joint_names if name not in pos_map]
        if missing:
            raise RuntimeError(f"Missing joints in state feedback: {missing}")

        self.command_joint_names = [
            js.name[i] for i in range(js.count) if js.name[i] in self.joint_index
        ]
        if len(self.command_joint_names) != len(self.joint_names):
            raise RuntimeError("Failed to build HAL-order command joint list")

        self.initial_pos = [float(pos_map[name]) for name in self.joint_names]
        self.phase_initial_pos = list(self.initial_pos)

        # Reset runtime state
        self.phase_started = False
        self.phase_finished = False
        self.final_started = False
        self.finished = False
        self.step = 0

        # Load CSV trajectory if needed
        if self.entry_mode == ENTRY_STORE_DEFAULT:
            self._load_csv_trajectory()

        logger.info(
            f"[RUNNER] q1_stand_default pre_run_once: entry_mode={self.entry_mode}, "
            f"joints={len(self.joint_names)}"
        )

    def _load_csv_trajectory(self):
        """Load CSV trajectory for STORE_DEFAULT mode."""
        self.traj_data = []
        self.traj_index = 0
        try:
            with open(self.traj_fold2default_path, "r", encoding="utf-8") as f:
                reader = csv.reader(f)
                for row in reader:
                    if row:
                        self.traj_data.append([float(v) for v in row])
            logger.info(
                f"[RUNNER] q1_stand_default: loaded {len(self.traj_data)} trajectory frames"
            )
        except Exception as e:
            logger.error(f"[RUNNER] q1_stand_default: failed to load CSV trajectory: {e}")
            self.traj_data = []

    def run(self, js: JointState, imu: ImuState):
        """Execute one control step based on entry mode."""
        if self.entry_mode == ENTRY_STORE_DEFAULT:
            self._run_store_default(js)
        elif self.entry_mode == ENTRY_PASSIVE_DEFAULT:
            self._run_passive_default(js)
        else:
            self._run_other(js)

        self.step += 1

    def _run_passive_default(self, js):
        """Two-phase: PhaseRun (shoulder spread) → FinalRun (stand up)."""
        if not self.phase_finished:
            self._phase_run(js)
            return
        self._final_run(js)

    def _run_other(self, js):
        """Single-phase: direct cubic spline to default pose."""
        self._final_run(js)

    def _run_store_default(self, js):
        """CSV trajectory playback for STORE_DEFAULT entry."""
        if not self.traj_data:
            self.finished = True
            return

        if self.traj_index < len(self.traj_data):
            frame = self.traj_data[self.traj_index]
            self._publish_trajectory_frame(js, frame)
            self.traj_index += 1
        elif not self.finished:
            # Trajectory complete
            logger.info("[RUNNER] q1_stand_default: CSV trajectory complete")
            self.finished = True

    def _phase_run(self, js):
        """Phase 1: cubic spline to phase_joint_pos (shoulder spread).

        Mirrors C++ StandDefault::PhaseRun().
        """
        if not self.phase_started:
            self.phase_started = True
            logger.info("[RUNNER] q1_stand_default: starting PhaseRun (shoulder spread)")

        t = self.step * self.step_time
        pos_map, vel_map = self._get_state_maps(js)

        target_pos = []
        stiffness = []
        damping = []
        effort = []

        for joint_name in self.command_joint_names:
            idx = self.joint_index[joint_name]

            if joint_name in self.phase_joint_pos:
                # Cubic spline to phase target
                target = cubic_spline_pos(
                    self.initial_pos[idx],
                    0.0,
                    self.phase_joint_pos[joint_name],
                    0.0,
                    t,
                    self.phase_duration_time,
                )
                kp = self.kps[idx]
                kd = self.kds[idx]
            else:
                # Hold current position (zero stiffness/damping)
                target = pos_map.get(joint_name, 0.0)
                kp = 0.0
                kd = 0.0

            target_pos.append(target)
            stiffness.append(kp)
            damping.append(kd)
            effort.append(
                compute_pd_effort(target, pos_map.get(joint_name, 0.0), vel_map.get(joint_name, 0.0), kp, kd)
            )

        self.publish(target_pos, stiffness, damping, effort, len(target_pos))

        # Check phase completion
        if t >= self.phase_duration_time:
            self.phase_finished = True
            # Capture current state as initial for FinalRun
            self.phase_initial_pos = [pos_map.get(name, 0.0) for name in self.joint_names]
            logger.info("[RUNNER] q1_stand_default: PhaseRun complete, entering FinalRun")

    def _final_run(self, js):
        """Phase 2 (or only phase for OTHER entry): cubic spline to default_pos.

        Mirrors C++ StandDefault::FinalRun().
        """
        if not self.final_started:
            self.final_started = True
            self._final_start_step = self.step
            logger.info("[RUNNER] q1_stand_default: starting FinalRun (stand up)")

        t = (self.step - self._final_start_step) * self.step_time
        pos_map, vel_map = self._get_state_maps(js)

        target_pos = []
        stiffness = []
        damping = []
        effort = []

        for joint_name in self.command_joint_names:
            idx = self.joint_index[joint_name]
            target = cubic_spline_pos(
                self.phase_initial_pos[idx],
                0.0,
                self.default_pos[idx],
                0.0,
                t,
                self.duration_time,
            )
            kp = self.kps[idx]
            kd = self.kds[idx]
            target_pos.append(target)
            stiffness.append(kp)
            damping.append(kd)
            effort.append(
                compute_pd_effort(target, pos_map.get(joint_name, 0.0), vel_map.get(joint_name, 0.0), kp, kd)
            )

        self.publish(target_pos, stiffness, damping, effort, len(target_pos))

        # Check completion
        if t >= self.duration_time:
            if not self.finished:
                self.finished = True
                logger.info("[RUNNER] q1_stand_default: FinalRun complete")

    def _publish_trajectory_frame(self, js, frame):
        """Publish one frame from CSV trajectory."""
        pos_map, vel_map = self._get_state_maps(js)

        target_pos = []
        stiffness = []
        damping = []
        effort = []

        for joint_name in self.command_joint_names:
            idx = self.joint_index[joint_name]
            target = frame[idx] if idx < len(frame) else 0.0
            kp = self.kps[idx]
            kd = self.kds[idx]
            target_pos.append(target)
            stiffness.append(kp)
            damping.append(kd)
            effort.append(
                compute_pd_effort(target, pos_map.get(joint_name, 0.0), vel_map.get(joint_name, 0.0), kp, kd)
            )

        self.publish(target_pos, stiffness, damping, effort, len(target_pos))

    def _get_state_maps(self, js):
        """Get joint state as position and velocity dictionaries from injected JointState."""
        pos_map = {}
        vel_map = {}
        for i in range(js.count):
            name = js.name[i]
            pos_map[name] = float(js.position[i])
            vel_map[name] = float(js.velocity[i]) if i < len(js.velocity) else 0.0
        return pos_map, vel_map

    def exit_check(self):
        """Check exit conditions.

        Mirrors C++ StandDefault::ExitCheck():
        - Exit on STORE_DEFAULT trajectory completion
        - Exit on total duration exceeded
        - Exit on finished flag
        - Exit on interrupt request
        """
        if self.is_interrupt_requested():
            return True

        if self.entry_mode == ENTRY_STORE_DEFAULT and self.traj_index >= len(self.traj_data):
            return True

        total_duration = self.phase_duration_time + self.duration_time
        if self.step * self.step_time >= total_duration:
            return True

        return self.finished

    def after_exit(self):
        """No-op: let CmdCache retain the last valid command from the final run() tick.

        Previously sent effort=[0.0]*n which caused joint pop-up on transition
        (e.g. BIPED_STAND_DEFAULT → LIE_FACE_UP elbow bounce).
        """
        logger.info(f"[Q1StandDefaultRunner] after_exit: no-op (CmdCache retains last command)")
