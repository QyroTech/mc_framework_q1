# -*- coding: utf-8 -*-
"""
Runner factory.
Maps to C++ src/use_cases/runner_factory.cpp

Global runner registry + RunnerFactory class for full lifecycle creation.
"""
from typing import Callable, Dict, Optional

import numpy as np
from loguru import logger

from ..entities.runner_base import RunnerBase, RunnerConfigBase, PublishFn
from ..entities.types import CmdData
from ..common.config_types import (
    SlotDef, RunnerConfig,
    ClassicRunnerConfig, RlRunnerConfig,
    DampingRunnerConfig, ZeroTorqueRunnerConfig, McCoreBridgeConfig,
)
from ..common.hal_interface import HalInterface
from ..common.icmd_cache import ICmdCache
from ..common.yaml_loader import (
    load_classic_config, load_rl_config,
    load_damping_config, load_zero_torque_config,
    load_mc_core_bridge_config, load_lie_down_config,
)


# ── Runner type → creator function ──
RunnerCreator = Callable[[PublishFn], RunnerBase]

# Global registry
_RUNNER_REGISTRY: Dict[str, RunnerCreator] = {}


def register_runner(runner_type: str, creator: RunnerCreator):
    """Register a runner type with its creator function."""
    _RUNNER_REGISTRY[runner_type] = creator
    logger.info(f"RunnerFactory: registered '{runner_type}' → {creator}")


def create_runner_instance(runner_type: str, publish_fn: PublishFn) -> Optional[RunnerBase]:
    """Create a runner instance (just new, no init)."""
    creator = _RUNNER_REGISTRY.get(runner_type)
    if creator is None:
        logger.error(f"RunnerFactory: type not registered: '{runner_type}'")
        return None
    return creator(publish_fn)


class RunnerFactory:
    """
    Full lifecycle runner factory:
    new → configure → init → set_hal → post_init
    """

    def __init__(self, hal: Optional[HalInterface] = None, cmd_cache: Optional[ICmdCache] = None,
                 request_action_fn: Optional[Callable[[str], None]] = None):
        self._hal = hal
        self._cmd_cache = cmd_cache
        self._request_action_fn = request_action_fn

    def _make_publish_fn(self) -> PublishFn:
        """Create a PublishFn that writes to the command cache.

        Pre-allocates CmdData to avoid allocation in hot path.
        """
        cache = self._cmd_cache
        # Pre-allocate CmdData for publishing (reused across calls)
        cmd = CmdData()

        def publish_fn(pos, kp, kd, effort, count):
            if cache is None:
                return
            cmd.count = count
            n = min(count, len(cmd.position))
            # Copy numpy arrays (or list-like) into pre-allocated buffer
            if hasattr(pos, '__len__') and not isinstance(pos, np.ndarray):
                # list or tuple: convert slice
                cmd.position[:n] = np.array(pos[:n], dtype=np.float64)
                cmd.kp[:n] = np.array(kp[:n], dtype=np.float64)
                cmd.kd[:n] = np.array(kd[:n], dtype=np.float64)
                cmd.effort[:n] = np.array(effort[:n], dtype=np.float64) if effort is not None else 0.0
            else:
                # numpy array: direct slice copy
                cmd.position[:n] = pos[:n]
                cmd.kp[:n] = kp[:n]
                cmd.kd[:n] = kd[:n]
                cmd.effort[:n] = effort[:n] if effort is not None else 0.0
            cache.write(cmd)

        return publish_fn

    def _load_config(self, slot_def: SlotDef) -> RunnerConfig:
        """Load runner-specific config from YAML file."""
        rt = slot_def.runner_type
        name = slot_def.name
        cfg_path = slot_def.cfg_path

        # Determine config type from runner_type or name
        if rt == "lie_down" or name in ("lie_down", "rl_q1_lie_down"):
            config = load_lie_down_config(cfg_path)
        elif rt in ("classic", "quad_stand", "q1_stand_default"):
            config = load_classic_config(cfg_path)
        elif rt in ("rl", "rl_quad_terrain", "rl_quad_walk", "mimic_opensource_v2"):
            config = load_rl_config(cfg_path)
        elif rt == "damping":
            config = load_damping_config(cfg_path)
        elif rt == "zero_torque":
            config = load_zero_torque_config(cfg_path)
        elif rt == "mc_core_bridge":
            config = load_mc_core_bridge_config(cfg_path)
        # Fallback: try name-based matching for Q1 runners
        elif name in ("q1_stand_default", "biped_stand_default"):
            config = load_classic_config(cfg_path)
        elif name in ("mimic_opensource_v2", "rl_q1_stand_up", "rl_q1_lie_down"):
            config = load_rl_config(cfg_path)
        elif name == "damping":
            config = load_damping_config(cfg_path)
        elif name == "zero_torque":
            config = load_zero_torque_config(cfg_path)
        elif name == "mc_core_runner":
            config = load_mc_core_bridge_config(cfg_path)
        else:
            raise ValueError(f"Unknown runner type: {rt} (name={name})")

        config.cfg_path = cfg_path
        return config

    def create_runner(self, slot_def: SlotDef, action_name: str) -> Optional[RunnerBase]:
        """
        Full runner creation lifecycle:
        1. Create instance via registry
        2. Set name
        3. Load and apply config
        4. Initialize (loads ONNX models etc.)
        5. Set HAL
        6. post_init (HAL-dependent init)
        """
        publish_fn = self._make_publish_fn()

        # Try lookup by name first (Q1 convention), then by runner_type
        lookup_key = slot_def.name or slot_def.runner_type
        runner = create_runner_instance(lookup_key, publish_fn)
        if runner is None:
            # Fallback: try the other key
            fallback_key = slot_def.runner_type if slot_def.name else slot_def.name
            if fallback_key:
                runner = create_runner_instance(fallback_key, publish_fn)
        if runner is None:
            logger.error(f"RunnerFactory: failed to create runner "
                         f"name={slot_def.name}, type={slot_def.runner_type}")
            return None

        # Inject request_action_fn so runner can request transitions
        if self._request_action_fn:
            runner.set_request_action_fn(self._request_action_fn)

        runner.set_name(action_name)

        try:
            config = self._load_config(slot_def)
            # Inject motion params from slot_def into config if available
            if hasattr(config, 'motion_name') and slot_def.motion_name:
                config.motion_name = slot_def.motion_name
            if hasattr(config, 'onnx_model_path') and slot_def.model_path:
                config.onnx_model_path = slot_def.model_path
            if hasattr(config, 'trajectory_path') and slot_def.trajectory_path:
                config.trajectory_path = slot_def.trajectory_path
            runner.configure(config)
        except Exception as e:
            logger.error(f"RunnerFactory: configure failed for {action_name}: {e}")
            return None

        try:
            runner.init()  # ONNX models loaded here
        except Exception as e:
            logger.error(f"RunnerFactory: init failed for {action_name}: {e}")
            return None

        if self._hal:
            runner.set_hal(self._hal)

        try:
            runner.post_init()  # HAL-dependent init
        except Exception as e:
            logger.error(f"RunnerFactory: post_init failed for {action_name}: {e}")
            return None

        logger.info(f"RunnerFactory: created runner for action={action_name}")
        return runner
