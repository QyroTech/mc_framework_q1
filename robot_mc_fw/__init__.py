# -*- coding: utf-8 -*-
"""
MC Framework Q1 - Clean Architecture (4-Layer)

Layers:
  entities  — Domain types (JointState, ImuState, CmdData, RunnerBase)
  common    — Infrastructure (HalInterface, config_types, yaml_loader)
  use_cases — Business logic (ActionScheduler, TransitionValidator)
  adapters  — Implementations (Ros2Hal, ClassicRunner, DampingRunner)
"""

# ── Entities ──
from .entities.types import JointState, ImuState, CmdData
from .entities.runner_base import RunnerBase, PublishFn

# ── Common ──
from .common.hal_interface import HalInterface
from .common.config_types import (
    FrameworkConfig, RobotConfig,
    ClassicRunnerConfig, RlRunnerConfig,
    DampingRunnerConfig, ZeroTorqueRunnerConfig, McCoreBridgeConfig,
    SlotDef, TransitionRules, SequenceStep, ActionSequence,
)

# ── Use Cases ──
from .use_cases.action_scheduler import ActionScheduler
from .use_cases.runner_factory import RunnerFactory, register_runner
from .use_cases.transition_validator import TransitionValidator
from .use_cases.action_sequencer import ActionSequencer
from .use_cases.slot import Slot
from .use_cases.preload_pool import PreloadPool

# ── Adapters ──
from .adapters.cached_cmd import CmdCache

# ── YAML Loader ──
from .common.yaml_loader import load_framework_config

__all__ = [
    # Entities
    "JointState", "ImuState", "CmdData",
    "RunnerBase", "PublishFn",
    # Common
    "HalInterface",
    "FrameworkConfig", "RobotConfig",
    "ClassicRunnerConfig", "RlRunnerConfig",
    "DampingRunnerConfig", "ZeroTorqueRunnerConfig", "McCoreBridgeConfig",
    "SlotDef", "TransitionRules", "SequenceStep", "ActionSequence",
    # Use Cases
    "ActionScheduler", "RunnerFactory", "register_runner",
    "TransitionValidator", "ActionSequencer", "Slot", "PreloadPool",
    # Adapters
    "CmdCache",
    # YAML
    "load_framework_config",
]
