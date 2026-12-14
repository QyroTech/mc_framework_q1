# -*- coding: utf-8 -*-
"""
Main entry point for the MC framework (clean architecture).
Composition root that wires all components together.
Maps to C++ main.cpp.
"""
import os
import signal
import sys
import threading
import time
from typing import Optional

from loguru import logger

from .adapters.cached_cmd import CmdCache
from .adapters.ros2_hal import Ros2Hal
from .adapters.classic_runner import ClassicRunner
from .adapters.damping_runner import DampingRunner
from .adapters.lie_down_runner import LieDownRunner
from .adapters.mc_core_bridge_runner import McCoreBridgeRunner
from .adapters.zero_torque_runner import ZeroTorqueRunner
from .common.config_types import FrameworkConfig
from .common.yaml_loader import load_framework_config
from .entities.runner_base import RunnerBase
from .common.threads import (
    ThreadContext,
    comm_thread_func,
    publish_thread_func,
    control_thread_func,
)
from .use_cases.action_scheduler import ActionScheduler
from .use_cases.runner_factory import RunnerFactory, register_runner


# ── Global state ──
g_stop_flag = threading.Event()
g_shutdown_in_progress = threading.Event()


def signal_handler(sig, frame):
    """Handle SIGINT/SIGTERM for graceful shutdown."""
    logger.info(f"Received signal {sig}, initiating shutdown...")
    g_shutdown_in_progress.set()


def register_all_runners():
    """Register default runner types (skip if already registered by user)."""
    from .use_cases.runner_factory import _RUNNER_REGISTRY
    defaults = {
        "classic": lambda pf: ClassicRunner(pf),
        "lie_down": lambda pf: LieDownRunner(pf),
        "damping": lambda pf: DampingRunner(pf),
        "zero_torque": lambda pf: ZeroTorqueRunner(pf),
        "mc_core_bridge": lambda pf: McCoreBridgeRunner(pf),
    }
    for name, creator in defaults.items():
        if name not in _RUNNER_REGISTRY:
            register_runner(name, creator)
    logger.info("All default runners registered")


def main(config_dir: str, shm_name: Optional[str] = None, sequence_name: Optional[str] = None):
    """
    Main entry point.
    Maps to C++ main.cpp.
    """
    logger.info("=== MC Framework Q1 Python Process ===")

    # 1. Register signal handlers
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # 2. Load configuration
    logger.info(f"Loading config from {config_dir}")
    cfg = load_framework_config(config_dir)
    logger.info(f"Config loaded: robot={cfg.robot.robot_name}")

    # 3. Create HAL
    hal = Ros2Hal(cfg.robot)

    # 4. Register all runners (defaults + user-registered)
    register_all_runners()

    # 5. Create CmdCache
    cmd_cache = CmdCache()

    # 6. Create ActionScheduler
    scheduler = ActionScheduler(
        cfg.rules,
        cfg.sequences,
        cfg.slots,
        cmd_cache,
        hal,
    )

    # 7. Preload all runners
    scheduler.preload_runners()

    # 8. Create ThreadContext
    ctx = ThreadContext()

    # 9. Setup publish_tick: read CmdCache → publish to HAL
    def publish_tick():
        cmd = cmd_cache.read_buffer()
        if cmd.count > 0:
            if not hal.is_publish_paused():
                hal.publish_command(cmd.position, cmd.kp, cmd.kd, cmd.count, cmd.effort)

    ctx.publish_tick = publish_tick

    # 10. Setup control_tick: read sensors → slot.tick → scheduler.tick
    # NOTE: Do NOT call hal.spin_once() here — the comm_thread owns the
    # executor exclusively. Calling spin_once from two threads causes
    # "generator already executing" on ROS2's SingleThreadedExecutor.
    def control_tick():
        js = hal.joint_state_buffer().read()
        imu = hal.imu_state_buffer().read()
        scheduler.slot().tick(js, imu)
        scheduler.tick()

    ctx.control_tick = control_tick

    # 11. Setup get_period_ms
    ctx.get_period_ms = lambda: scheduler.slot().period_ms()

    # 12. Setup comm_tick
    ctx.comm_tick = hal.spin_once

    # 13. Start threads
    logger.info("Starting threads...")

    # Comm thread (spin ROS2)
    comm_thread = threading.Thread(
        target=comm_thread_func,
        args=(ctx,),
        name="comm_thread",
    )
    comm_thread.daemon = True
    comm_thread.start()

    # Wait for first sensor data
    logger.info("Waiting for first sensor data...")
    if not hal.wait_for_state(timeout_ms=120000):
        logger.warning("Timed out waiting for sensor data, continuing anyway")

    # Publish thread (convert frequency Hz → period ms)
    publish_period_ms = 1000.0 / cfg.robot.joint_command_publish_frequency
    logger.info(f"Publish thread period: {publish_period_ms:.2f} ms "
                f"({cfg.robot.joint_command_publish_frequency} Hz)")
    pub_thread = threading.Thread(
        target=publish_thread_func,
        args=(ctx, publish_period_ms),
        name="pub_thread",
    )
    pub_thread.daemon = True
    pub_thread.start()

    # Control thread (dynamic period)
    ctrl_thread = threading.Thread(
        target=control_thread_func,
        args=(ctx,),
        name="ctrl_thread",
    )
    ctrl_thread.daemon = True
    ctrl_thread.start()

    logger.info("All threads started")

    # 14. Auto-start sequence
    if sequence_name:
        logger.info(f"Starting sequence '{sequence_name}'...")
        scheduler.start_sequence(sequence_name)
    elif "default" in cfg.sequences:
        logger.info("Starting default sequence...")
        scheduler.start_sequence("default")
    elif cfg.sequences:
        first_seq = list(cfg.sequences.keys())[0]
        logger.info(f"No 'default' sequence, starting '{first_seq}'...")
        scheduler.start_sequence(first_seq)
    else:
        logger.warning("No sequences defined, scheduler idle")

    # 15. Wait for shutdown signal
    logger.info("Running... Press Ctrl+C to stop")
    while not g_shutdown_in_progress.is_set():
        time.sleep(0.1)

    logger.info("Shutdown initiated...")

    # 16. Graceful shutdown
    scheduler.stop_sequence()

    # If current runner is McCoreBridgeRunner, wait for it to yield
    current_runner = scheduler.slot().current_runner()
    if isinstance(current_runner, McCoreBridgeRunner):
        logger.info("Shutdown: current runner is McCoreBridgeRunner, waiting for yield...")
        if not current_runner.graceful_shutdown(timeout_ms=15000):
            logger.error("Shutdown: mc_core did not yield within 15s, forcing continue")

    # Q1-specific: posture-aware shutdown
    _posture_aware_shutdown(scheduler, cfg, hal)

    # 17. Stop threads
    logger.info("Stopping threads...")
    ctx.stop_flag.set()
    g_stop_flag.set()

    comm_thread.join(timeout=2.0)
    pub_thread.join(timeout=2.0)
    ctrl_thread.join(timeout=2.0)

    logger.info("=== MC Framework Q1 Python Process exited ===")


def _posture_aware_shutdown(scheduler, cfg, hal):
    """
    Posture-aware shutdown for Q1:
    - If standing: transition to LIE_FACE_UP, then DAMPING
    - If lying: transition to DAMPING directly
    """
    try:
        # Try to import Q1 posture detection
        from examples.runners.common.q1_posture import detect_q1_posture, STANDING

        imu = hal.imu_state_buffer().read()
        if imu:
            posture, gx, gy, gz = detect_q1_posture(imu)
            logger.info(f"Shutdown: detected posture: {posture} (gx={gx:.2f}, gy={gy:.2f}, gz={gz:.2f})")

            if posture == STANDING:
                # Robot is standing — execute lie-down sequence first
                if "LIE_FACE_UP" in cfg.slots:
                    logger.info("Shutdown: transitioning to LIE_FACE_UP...")
                    scheduler.request_action("LIE_FACE_UP")

                    # Wait for lie-down to complete
                    deadline = time.monotonic() + 10.0
                    while time.monotonic() < deadline:
                        if scheduler.current_action() == "LIE_FACE_UP":
                            if scheduler.slot().is_current_done():
                                logger.info("Shutdown: LIE_FACE_UP completed")
                                break
                        time.sleep(0.1)
            else:
                logger.info(f"Shutdown: posture is {posture}, skipping lie-down")

    except ImportError:
        logger.warning("Shutdown: q1_posture module not available, skipping posture detection")
    except Exception as e:
        logger.warning(f"Shutdown: posture detection failed: {e}")

    # Transition to damping for safe shutdown
    if "DAMPING_DEFAULT" in cfg.slots:
        logger.info("Shutdown: transitioning to DAMPING_DEFAULT...")
        scheduler.request_action("DAMPING_DEFAULT")

        # Wait for damping to complete
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if scheduler.current_action() == "DAMPING_DEFAULT":
                if scheduler.slot().is_current_done():
                    logger.info("Shutdown: DAMPING_DEFAULT completed")
                    break
            time.sleep(0.1)
    else:
        logger.warning("Shutdown: DAMPING_DEFAULT not in slots, skipping damping")

    # Transition to zero-torque
    if "ZERO_TORQUE" in cfg.slots:
        logger.info("Shutdown: transitioning to ZERO_TORQUE...")
        scheduler.request_action("ZERO_TORQUE")

        # Wait for transition to start
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if scheduler.current_action() == "ZERO_TORQUE":
                logger.info("Shutdown: ZERO_TORQUE transition started")
                break
            time.sleep(0.05)

        # Wait for completion
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if scheduler.slot().is_current_done():
                logger.info("Shutdown: ZERO_TORQUE motion completed")
                break
            time.sleep(0.05)
    else:
        logger.warning("Shutdown: ZERO_TORQUE not in slots, skipping zero-torque")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python -m robot_mc_fw.main <config_dir> [shm_name] [sequence_name]")
        sys.exit(1)

    config_dir = sys.argv[1]
    shm_name = sys.argv[2] if len(sys.argv) > 2 else None
    sequence_name = sys.argv[3] if len(sys.argv) > 3 else None

    main(config_dir, shm_name, sequence_name)
