# -*- coding: utf-8 -*-
"""
YAML configuration loader.
Maps to C++ src/common/yaml_loader.cpp

Loads robot.yaml, scheduler/action_setting.yaml,
scheduler/action_ruler.yaml, scheduler/action_sequence.yaml
and individual runner configs into typed dataclasses.
"""
import os
from typing import Any, Dict, List
from loguru import logger
import yaml

from .config_types import (
    RobotConfig,
    ClassicRunnerConfig,
    RlRunnerConfig,
    DampingRunnerConfig,
    ZeroTorqueRunnerConfig,
    McCoreBridgeConfig,
    LieDownRunnerConfig,
    SlotDef,
    TransitionRules,
    SequenceStep,
    ActionSequence,
    FrameworkConfig,
    JointDef,
    DampingJointDef,
)


# ── Generic YAML loading ──


def load_yaml(path: str) -> Any:
    """Load a YAML file and return its contents as a Python object."""
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


# ── Helpers ──


def _resolve_path(base_dir: str, path: str) -> str:
    """Resolve a relative path against a base directory."""
    if os.path.isabs(path):
        return path
    return os.path.normpath(os.path.join(base_dir, path))

def _infer_runner_type(node: dict) -> str:
    """Infer runner type from config file's top-level keys."""
    if "BaseConfig" in node:
        return "rl"
    if "damping_value" in node:
        return "damping"
    if "zero_torque" in node:
        return "zero_torque"
    if node.get("runner_name") == "mc_core_bridge":
        return "mc_core_bridge"
    if "lying_positions" in node or "interpolation_duration" in node:
        return "lie_down"
    return "classic"


# ── robot.yaml ──

def _load_robot_config(path: str) -> RobotConfig:
    with open(path, "r", encoding="utf-8") as f:
        node = yaml.safe_load(f) or {}

    cfg = RobotConfig()
    cfg.robot_name = node.get("robot_name", "")
    cfg.joint_command_topic = node.get("joint_command_topic", "")
    cfg.joint_state_topic = node.get("joint_state_topic", "")
    cfg.imu_topic = node.get("imu_topic", "")
    cfg.joint_command_publish_frequency = float(node.get("joint_command_publish_frequency", 500.0))
    cfg.joint_order = node.get("joint_order", [])
    return cfg


# ── scheduler/action_setting.yaml → slots ──

def _load_slots(path: str) -> Dict[str, List[SlotDef]]:
    slots: Dict[str, List[SlotDef]] = {}
    if not os.path.exists(path):
        return slots

    with open(path, "r", encoding="utf-8") as f:
        node = yaml.safe_load(f) or {}

    # transition_actions
    for action_name, entries in (node.get("transition_actions") or {}).items():
        slot_list = []
        for entry in entries:
            period_ms = int(entry.get("period_ms", 1))
            priority = int(entry.get("priority", 0))
            cpu_affinity = entry.get("cpu_affinity", [])
            for r in (entry.get("runners") or []):
                sd = SlotDef(
                    name=r.get("name", ""),
                    runner_type="",
                    cfg_path=r.get("cfg_path", ""),
                    period_ms=period_ms,
                    priority=priority,
                    cpu_affinity=cpu_affinity,
                    motion_name=r.get("motion_name", ""),
                    model_path=r.get("model_path", ""),
                    trajectory_path=r.get("trajectory_path", ""),
                )
                slot_list.append(sd)
        slots[action_name] = slot_list

    # resident_actions (merge, transition takes priority)
    for action_name, entries in (node.get("resident_actions") or {}).items():
        if action_name in slots:
            continue
        slot_list = []
        for entry in entries:
            period_ms = int(entry.get("period_ms", 1))
            priority = int(entry.get("priority", 0))
            cpu_affinity = entry.get("cpu_affinity", [])
            for r in (entry.get("runners") or []):
                sd = SlotDef(
                    name=r.get("name", ""),
                    runner_type="",
                    cfg_path=r.get("cfg_path", ""),
                    period_ms=period_ms,
                    priority=priority,
                    cpu_affinity=cpu_affinity,
                    motion_name=r.get("motion_name", ""),
                    model_path=r.get("model_path", ""),
                    trajectory_path=r.get("trajectory_path", ""),
                )
                slot_list.append(sd)
        slots[action_name] = slot_list

    return slots


# ── scheduler/action_ruler.yaml → TransitionRules ──

def _load_rules(path: str) -> TransitionRules:
    rules = TransitionRules()
    if not os.path.exists(path):
        return rules

    with open(path, "r", encoding="utf-8") as f:
        node = yaml.safe_load(f) or {}

    cr = node.get("common_rules") or {}
    rules.allow_all_switch_to = cr.get("allow_all_switch_to", [])
    rules.allow_switch_to_all = cr.get("allow_switch_to_all", [])
    rules.skip_actions = cr.get("skip_actions", [])

    for name, ctrl in (node.get("action_rules") or {}).items():
        rules.action_rules[name] = ctrl.get("next_actions", [])

    return rules


# ── scheduler/action_sequence.yaml → sequences ──

def _load_sequences(path: str) -> Dict[str, ActionSequence]:
    seqs: Dict[str, ActionSequence] = {}
    if not os.path.exists(path):
        return seqs

    with open(path, "r", encoding="utf-8") as f:
        node = yaml.safe_load(f) or {}

    for seq_name, seq_node in node.items():
        seq = ActionSequence()
        for a in (seq_node.get("actions") or []):
            step = SequenceStep(
                action=a.get("action", ""),
                duration_sec=float(a.get("duration_sec", 0.0)),
            )
            seq.actions.append(step)
        seq.end_action = seq_node.get("end_action", "")
        seqs[seq_name] = seq

    return seqs


# ── Individual runner configs ──

def load_classic_config(cfg_path: str) -> ClassicRunnerConfig:
    with open(cfg_path, "r", encoding="utf-8") as f:
        node = yaml.safe_load(f) or {}

    cfg = ClassicRunnerConfig()
    cfg.cfg_path = cfg_path
    cfg.step_time = float(node.get("step_time", 0.001))
    cfg.phase_duration = float(node.get("phase_duration_time", 1.0))
    cfg.exit_timeout = float(node.get("exit_timeout", 2.0))
    cfg.exit_position_threshold = float(node.get("exit_position_threshold", 0.2))
    cfg.interp_method = node.get("interp_method", "smoothstep")

    for j in (node.get("joints") or []):
        jd = JointDef(
            name=j.get("name", ""),
            kp=float(j.get("kp", 30.0)),
            kd=float(j.get("kd", 1.0)),
            position=float(j.get("position", 0.0)),
            kp_d=float(j.get("kp_d", 0.0)),
            kd_d=float(j.get("kd_d", 0.0)),
        )
        cfg.joints.append(jd)

    return cfg


def load_rl_config(cfg_path: str) -> RlRunnerConfig:
    with open(cfg_path, "r", encoding="utf-8") as f:
        node = yaml.safe_load(f) or {}

    cfg = RlRunnerConfig()
    cfg.cfg_path = cfg_path
    cfg_dir = os.path.dirname(cfg_path)

    # BaseConfig
    base = node.get("BaseConfig") or {}
    cfg.dt = float(base.get("dt", 0.01))
    cfg.policy_dt = float(base.get("policy_dt", 0.01))
    cfg.decimation = int(base.get("decimation", 1))
    cfg.obs_nums = int(base.get("obs_nums", 52))
    cfg.action_nums = int(base.get("action_nums", 14))

    policy = base.get("policy") or {}
    model_path = policy.get("path", "")
    if model_path:
        if not os.path.isabs(model_path):
            model_path = os.path.normpath(os.path.join(cfg_dir, model_path))
        cfg.onnx_model_path = model_path

    cfg.joints_name = base.get("joints_name", [])
    cfg.action_scale = [float(v) for v in base.get("action_scale", [])]
    cfg.imu_pitch_offset = float(base.get("imu_pitch_offset", 0.0))

    # ACConfig
    ac = node.get("ACConfig") or {}
    infer = ac.get("infer") or {}
    cfg.frame_stack = int(infer.get("frame_stack", 10))

    clips = ac.get("clips") or {}
    cfg.obs_clip = float(clips.get("obs_clip", 100.0))
    cfg.action_clip = float(clips.get("action_clip", 100.0))

    reduction = ac.get("reduction") or {}
    cfg.wheel_reduction = float(reduction.get("wheel_reduction", 1.0))
    cfg.hip_reduction = float(reduction.get("hip_reduction", 1.0))

    cfg.wheel_stiffness_increase_time = float(ac.get("wheel_stiffness_increase_time", 5.0))
    cfg.joint_pos_clip = bool(ac.get("joint_pos_clip", False))
    cfg.tau_limit = [float(v) for v in ac.get("tau_limit", [])]

    action = ac.get("action") or {}
    act = action.get("activation") or []
    cfg.activation = [float(v) for v in act]

    robot = ac.get("robot") or {}
    cfg.kps = [float(v) for v in robot.get("kps", [])]
    cfg.kds = [float(v) for v in robot.get("kds", [])]
    cfg.default_dof_pos = [float(v) for v in robot.get("default_dof_pos", [])]

    # WalkConfig
    walk = node.get("WalkConfig") or {}
    oi = walk.get("obs_index") or {}
    cfg.obs_imu_omega = int(oi.get("imu_omega", 0))
    cfg.obs_imu_euler = int(oi.get("imu_euler", 3))
    cfg.obs_pos = int(oi.get("pos", 6))
    cfg.obs_vel = int(oi.get("vel", 18))
    cfg.obs_action = int(oi.get("action", 32))
    cfg.obs_command = int(oi.get("command", 46))
    cfg.obs_cpg = int(oi.get("cpg", 49))

    os_node = walk.get("obs_scales") or {}
    cfg.scale_dof_pos = float(os_node.get("dof_pos", 1.0))
    cfg.scale_dof_vel = float(os_node.get("dof_vel", 0.05))
    cfg.scale_lin_vel = float(os_node.get("lin_vel", 1.0))
    cfg.scale_ang_vel = float(os_node.get("ang_vel", 0.25))

    if "transition_window_duration" in walk:
        cfg.transition_window_duration = float(walk["transition_window_duration"])
    elif "custom" in walk and "transition_duration" in walk["custom"]:
        cfg.transition_window_duration = float(walk["custom"]["transition_duration"])

    filt = walk.get("filter") or {}
    cfg.q_vel_cutoff_freq = [float(v) for v in filt.get("q_vel_cutoff_freq", [])]
    cfg.imu_vel_cutoff_freq = float(filt.get("imu_vel_cutoff_freq", 0.0))

    # WalkConfig command_scales / custom / csv
    cs = walk.get("command_scales") or {}
    for k, v in cs.items():
        try:
            cfg.command_scales[k] = float(v)
        except (ValueError, TypeError):
            pass

    custom = walk.get("custom") or {}
    for k, v in custom.items():
        try:
            cfg.custom[k] = float(v)
        except (ValueError, TypeError):
            pass

    cfg.csv_path = walk.get("csv_path", "")
    csv_cols = walk.get("mimic_csv_cols") or {}
    for k, v in csv_cols.items():
        cfg.csv_cols[k] = int(v)

    cfg.stand_actions = walk.get("stand_actions", [])

    ci = walk.get("cmd_input") or {}
    cfg.cmd_topic = ci.get("topic", "/aima/cmd/locomotion_vel")
    cfg.ext_cmd_timeout = float(ci.get("timeout", 1.0))

    if "stop_step_max_tilt" in custom:
        cfg.stop_step_max_tilt = float(custom["stop_step_max_tilt"])

    return cfg


def load_damping_config(cfg_path: str) -> DampingRunnerConfig:
    with open(cfg_path, "r", encoding="utf-8") as f:
        node = yaml.safe_load(f) or {}

    cfg = DampingRunnerConfig()
    cfg.cfg_path = cfg_path
    cfg.damping_value = float(node.get("damping_value", 3.0))
    cfg.step_time = float(node.get("step_time", 0.001))

    for j in (node.get("joints") or []):
        jd = DampingJointDef(
            name=j.get("name", ""),
            kd=float(j.get("kd", 0.0)),
        )
        cfg.joints.append(jd)

    return cfg


def load_zero_torque_config(cfg_path: str) -> ZeroTorqueRunnerConfig:
    with open(cfg_path, "r", encoding="utf-8") as f:
        node = yaml.safe_load(f) or {}

    cfg = ZeroTorqueRunnerConfig()
    cfg.cfg_path = cfg_path
    cfg.step_time = float(node.get("step_time", 0.001))
    return cfg


def load_mc_core_bridge_config(cfg_path: str) -> McCoreBridgeConfig:
    with open(cfg_path, "r", encoding="utf-8") as f:
        node = yaml.safe_load(f) or {}

    cfg = McCoreBridgeConfig()
    cfg.cfg_path = cfg_path

    # Support nested 'params' key (Python format)
    root = node.get("params") or node

    cfg.action_name = root.get("action_name", "walk_run")
    cfg.duration_sec = float(root.get("duration_sec", 0.0))
    cfg.shm_name = root.get("shm_name", "/mc_state")
    cfg.handoff_timeout_sec = float(root.get("handoff_timeout_sec", 5.0))

    return cfg


def load_lie_down_config(cfg_path: str) -> LieDownRunnerConfig:
    with open(cfg_path, "r", encoding="utf-8") as f:
        node = yaml.safe_load(f) or {}

    cfg = LieDownRunnerConfig()
    cfg.cfg_path = cfg_path

    # Support both flat keys and nested 'params'
    root = node.get("params") or node

    cfg.target_positions = [float(v) for v in root.get("lying_positions", root.get("target_positions", []))]
    cfg.kp = float(root.get("kp", 50.0))
    cfg.kd = float(root.get("kd", 1.0))
    cfg.damping_kd = float(root.get("damping_kd", root.get("kd_damping", 5.0)))
    cfg.interpolation_duration = float(root.get("interpolation_duration", root.get("phase1_duration", 2.0)))
    cfg.damping_duration = float(root.get("damping_duration", root.get("phase2_duration", 1.0)))

    return cfg


# ── Main entry ──

def load_framework_config(config_dir: str) -> FrameworkConfig:
    """
    Load all framework configuration from a directory.

    Expected structure:
        config_dir/
            robot.yaml
            scheduler/
                action_setting.yaml
                action_ruler.yaml
                action_sequence.yaml
            actions/
                *.yaml (individual runner configs)
    """
    cfg = FrameworkConfig()

    # Load top-level configs
    robot_path = os.path.join(config_dir, "robot.yaml")
    if os.path.exists(robot_path):
        cfg.robot = _load_robot_config(robot_path)
    else:
        logger.warning(f"robot.yaml not found at {robot_path}")

    scheduler_dir = os.path.join(config_dir, "scheduler")
    cfg.slots = _load_slots(os.path.join(scheduler_dir, "action_setting.yaml"))
    cfg.rules = _load_rules(os.path.join(scheduler_dir, "action_ruler.yaml"))
    cfg.sequences = _load_sequences(os.path.join(scheduler_dir, "action_sequence.yaml"))

    # Infer runner_type for each slot and resolve cfg_path to absolute
    for action_name, slot_list in cfg.slots.items():
        for sd in slot_list:
            if sd.runner_type:
                continue  # already set, don't override

            # Try resolving relative to scheduler dir first, then absolute
            cfg_path = sd.cfg_path
            if not os.path.isabs(cfg_path):
                cfg_path = os.path.join(scheduler_dir, cfg_path)
            if not os.path.exists(cfg_path):
                logger.warning(f"Slot config not found: {cfg_path}")
                sd.runner_type = "unknown"
                continue

            with open(cfg_path, "r", encoding="utf-8") as f:
                runner_node = yaml.safe_load(f) or {}
            sd.runner_type = _infer_runner_type(runner_node)

            # If slot has explicit name, prefer it for registry lookup
            # Otherwise infer from runner_type + action name
            if not sd.name:
                if sd.runner_type == "rl":
                    if "TERRAIN" in action_name:
                        sd.name = "rl_quad_terrain"
                    elif "WALK" in action_name:
                        sd.name = "rl_quad_walk"
                elif sd.runner_type == "classic":
                    if "LIE_DOWN" in action_name:
                        sd.name = "lie_down"
                    elif "STAND" in action_name:
                        sd.name = "quad_stand"

            # Normalize to absolute path
            sd.cfg_path = os.path.abspath(cfg_path)

    return cfg
