# -*- coding: utf-8 -*-
"""
Register Q1-specific runners with the new clean architecture factory.

Runners are registered as lambda factories that receive a PublishFn callback.
This runs BEFORE robot_mc_fw.main.main() so Q1 runners override defaults.
"""
from robot_mc_fw.use_cases.runner_factory import register_runner

from .classic.q1_stand_default import Q1StandDefaultRunner
from .rl.q1_stand_up import Q1StandUpPositionRunner
from .rl.q1_lie_down import Q1LieDownRunner
from .rl.mimic_opensource_rl_controller_v2 import MimicOpensourceV2RLController
from .safety.damping import DampingRunner
from .safety.zero_torque import ZeroTorqueRunner
from .external.mc_core_runner import McCoreRunner


def register_builtin_runners():
    # Safety runners
    register_runner("damping_default", lambda pf: DampingRunner(pf))
    register_runner("damping", lambda pf: DampingRunner(pf))
    register_runner("zero_torque", lambda pf: ZeroTorqueRunner(pf))

    # Classic runners
    register_runner("q1_stand_default", lambda pf: Q1StandDefaultRunner(pf))
    register_runner("stand_default", lambda pf: Q1StandDefaultRunner(pf))

    # RL runners
    register_runner("rl_q1_stand_up", lambda pf: Q1StandUpPositionRunner(pf))
    register_runner("rl_q1_lie_down", lambda pf: Q1LieDownRunner(pf))
    register_runner("mimic_opensource_v2", lambda pf: MimicOpensourceV2RLController(pf))

    # External process runner
    register_runner("mc_core_runner", lambda pf: McCoreRunner(pf))
