# -*- coding: utf-8 -*-
"""
YAML configuration target structures.
Maps to C++ include/common/config_types.h

All configuration structs are Python dataclasses for type safety.
"""
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Union

from ..entities.runner_base import RunnerConfigBase


# ── 1. robot.yaml ──

@dataclass
class RobotConfig:
    robot_name: str = ""
    joint_command_topic: str = "/aima/hal/joint/command"
    joint_state_topic: str = "/aima/hal/joint/state"
    imu_topic: str = "/aima/hal/imu/state"
    joint_command_publish_frequency: float = 500.0
    joint_order: List[str] = field(default_factory=list)


# ── 2a. Classic runner config ──

@dataclass
class JointDef:
    name: str = ""
    kp: float = 30.0
    kd: float = 1.0
    position: float = 0.0
    kp_d: float = 0.0   # phase2 damping stiffness (LieDown)
    kd_d: float = 0.0   # phase2 damping (LieDown)


@dataclass
class ClassicRunnerConfig(RunnerConfigBase):
    name: str = ""
    step_time: float = 0.001
    phase_duration: float = 1.0
    exit_timeout: float = 2.0
    exit_position_threshold: float = 0.2
    interp_method: str = "smoothstep"
    joints: List[JointDef] = field(default_factory=list)


# ── 2b. RL runner config ──

@dataclass
class RlRunnerConfig(RunnerConfigBase):
    name: str = ""
    dt: float = 0.01
    onnx_model_path: str = ""
    obs_nums: int = 52
    action_nums: int = 14
    frame_stack: int = 10
    obs_clip: float = 100.0
    action_clip: float = 100.0
    transition_window_duration: float = 0.8

    joints_name: List[str] = field(default_factory=list)
    action_scale: List[float] = field(default_factory=list)
    activation: List[float] = field(default_factory=list)
    kps: List[float] = field(default_factory=list)
    kds: List[float] = field(default_factory=list)
    default_dof_pos: List[float] = field(default_factory=list)
    imu_pitch_offset: float = 0.0

    # obs_index
    obs_imu_omega: int = 0
    obs_imu_euler: int = 3
    obs_pos: int = 6
    obs_vel: int = 18
    obs_action: int = 32
    obs_command: int = 46
    obs_cpg: int = 49

    # obs_scales
    scale_dof_pos: float = 1.0
    scale_dof_vel: float = 0.05
    scale_lin_vel: float = 1.0
    scale_ang_vel: float = 0.25

    # filter
    q_vel_cutoff_freq: List[float] = field(default_factory=list)
    imu_vel_cutoff_freq: float = 0.0

    # Policy timing
    policy_dt: float = 0.01
    decimation: int = 1

    # Reduction
    wheel_reduction: float = 1.0
    hip_reduction: float = 1.0
    wheel_stiffness_increase_time: float = 5.0

    # Safety
    joint_pos_clip: bool = False
    tau_limit: List[float] = field(default_factory=list)

    # Subclass-specific
    runner_subtype: str = ""
    command_scales: Dict[str, float] = field(default_factory=dict)
    obs_scales: Dict[str, float] = field(default_factory=dict)
    custom: Dict[str, float] = field(default_factory=dict)
    csv_path: str = ""
    csv_cols: Dict[str, int] = field(default_factory=dict)

    # Terrain-specific
    stand_actions: List[str] = field(default_factory=list)
    cmd_topic: str = ""
    ext_cmd_timeout: float = 1.0
    stop_step_max_tilt: float = 0.15

    # Action name (set by scheduler at configure time)
    action_name: str = ""

    # Motion parameters (injected from SlotDef by RunnerFactory)
    motion_name: str = ""
    trajectory_path: str = ""


# ── 2c. Damping runner config ──

@dataclass
class DampingJointDef:
    name: str = ""
    kd: float = 0.0  # 0 = use damping_value


@dataclass
class DampingRunnerConfig(RunnerConfigBase):
    name: str = ""
    damping_value: float = 3.0
    step_time: float = 0.001
    joints: List[DampingJointDef] = field(default_factory=list)


# ── 2d. Zero-torque runner config ──

@dataclass
class ZeroTorqueRunnerConfig(RunnerConfigBase):
    name: str = ""
    step_time: float = 0.001


# ── 2e. McCore bridge runner config ──

@dataclass
class McCoreBridgeConfig(RunnerConfigBase):
    name: str = ""
    action_name: str = "walk_run"
    duration_sec: float = 0.0  # 0 = no time limit
    shm_name: str = "/mc_state"
    handoff_timeout_sec: float = 5.0


# ── 2f. Lie down runner config ──

@dataclass
class LieDownRunnerConfig(RunnerConfigBase):
    name: str = ""
    target_positions: List[float] = field(default_factory=list)
    kp: float = 50.0
    kd: float = 1.0
    damping_kd: float = 5.0
    interpolation_duration: float = 2.0
    damping_duration: float = 1.0


# ── RunnerConfig union type (factory/yaml_loader uses, Runner doesn't touch) ──
RunnerConfig = Union[
    ClassicRunnerConfig,
    RlRunnerConfig,
    DampingRunnerConfig,
    ZeroTorqueRunnerConfig,
    McCoreBridgeConfig,
    LieDownRunnerConfig,
]


# ── 3. scheduler/slots.yaml ──

@dataclass
class SlotDef:
    name: str = ""           # Q1: runner name from action_setting.yaml
    runner_type: str = ""    # "classic" | "rl" | "damping" | "mc_core_bridge"
    cfg_path: str = ""       # relative path, loader resolves to absolute
    period_ms: int = 1
    priority: int = 0
    cpu_affinity: List[int] = field(default_factory=list)
    motion_name: str = ""
    model_path: str = ""
    trajectory_path: str = ""


# action name → list of slots (supports multi-limb control)
ActionSlotsMap = Dict[str, List[SlotDef]]


# ── 4. scheduler/rules.yaml ──

@dataclass
class TransitionRules:
    allow_all_switch_to: List[str] = field(default_factory=list)
    allow_switch_to_all: List[str] = field(default_factory=list)
    skip_actions: List[str] = field(default_factory=list)
    action_rules: Dict[str, List[str]] = field(default_factory=dict)


# ── 5. scheduler/sequences.yaml ──

@dataclass
class SequenceStep:
    action: str = ""
    duration_sec: float = 0.0


@dataclass
class ActionSequence:
    actions: List[SequenceStep] = field(default_factory=list)
    end_action: str = ""


SequenceMap = Dict[str, ActionSequence]


# ── Total config ──

@dataclass
class FrameworkConfig:
    robot: RobotConfig = field(default_factory=RobotConfig)
    slots: ActionSlotsMap = field(default_factory=dict)
    rules: TransitionRules = field(default_factory=TransitionRules)
    sequences: SequenceMap = field(default_factory=dict)
