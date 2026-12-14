# -*- coding: utf-8 -*-
"""
McCore bridge runner adapter.
Maps to C++ src/adapters/mc_core_bridge_runner.cpp

Bridges to external mc_core_t1 (C++) process via POSIX shared memory.
When active:
  1. Write handoff pose + target_action to /dev/shm/mc_state
  2. Set ready_for_walk=1 to signal C++
  3. Wait for C++ to confirm walk_active=1
  4. Pause Python publisher (avoid DDS ownership conflicts)
  5. On duration expiry, set python_takeover=1 to reclaim control
  6. Resume Python publisher
"""
import mmap
import os
import struct
import time

import numpy as np
from loguru import logger

from ..entities.runner_base import RunnerBase, PublishFn
from ..entities.types import JointState, ImuState
from ..common.config_types import McCoreBridgeConfig

# ── POSIX SHM constants (must match mc_openfw_q1 SharedState layout) ──
SHM_SIZE = 4096
OFFSET_READY_FOR_WALK = 0
OFFSET_PYTHON_RUNNING = 1
OFFSET_PYTHON_STATE = 4
OFFSET_WALK_ACTIVE = 8
OFFSET_PYTHON_TAKEOVER = 9
OFFSET_HANDOFF_POSE_READY = 10
OFFSET_HANDOFF_JOINT_COUNT = 12
OFFSET_HANDOFF_NAMES = 16              # 22 joints × 32 bytes = 704 bytes
OFFSET_HANDOFF_POSITIONS = 720          # 22 floats × 4 bytes = 88 bytes
OFFSET_TARGET_ACTION = 808              # 32 bytes, null-terminated

HANDOFF_MAX_JOINTS = 22
HANDOFF_NAME_LEN = 32
TARGET_ACTION_LEN = 32


class McCoreBridgeRunner(RunnerBase):
    """
    Bridges control to external mc_core_t1 C++ process via POSIX SHM.
    """

    def __init__(self, publish_fn: PublishFn = None):
        super().__init__(publish_fn)
        self._cfg: McCoreBridgeConfig = None
        self._action_name: str = "walk_run"
        self._shm_name: str = "/mc_state"
        self._duration_sec: float = 0.0
        self._handoff_timeout_sec: float = 5.0

        self._shm_fd: int = -1
        self._shm_mm: mmap.mmap = None
        self._switch_called: bool = False
        self._cpp_was_active: bool = False
        self._action_start_time: float = None

    def configure(self, cfg: McCoreBridgeConfig):
        self._cfg = cfg
        self._action_name = cfg.action_name
        self._duration_sec = cfg.duration_sec
        self._shm_name = cfg.shm_name
        self._handoff_timeout_sec = cfg.handoff_timeout_sec
        logger.info(f"McCoreBridge: configured action={self._action_name}, "
                     f"duration={self._duration_sec}s, shm={self._shm_name}")

    def init(self):
        logger.info("McCoreBridge: init (lazy SHM attach in pre_run_once)")

    def pre_run_once(self, js: JointState, imu: ImuState):
        """Handoff sequence: write pose → signal ready → wait for C++ → pause publisher."""
        t0 = time.perf_counter()

        if not self._ensure_shm():
            logger.error("McCoreBridge: Cannot signal — shared memory not attached")
            return

        # 1. Write handoff pose from joint state
        n_joints = min(js.count, HANDOFF_MAX_JOINTS)
        if n_joints > 0:
            for i in range(n_joints):
                name_bytes = js.name[i].encode("utf-8")[:HANDOFF_NAME_LEN]
                name_padded = name_bytes.ljust(HANDOFF_NAME_LEN, b"\x00")
                offset = OFFSET_HANDOFF_NAMES + i * HANDOFF_NAME_LEN
                self._shm_mm.seek(offset)
                self._shm_mm.write(name_padded)

            self._shm_mm.seek(OFFSET_HANDOFF_POSITIONS)
            # numpy → bytes: cast to float32 and write raw bytes (zero-copy path)
            pos_bytes = js.position[:n_joints].astype(np.float32).tobytes()
            self._shm_mm.write(pos_bytes)

            self._shm_mm.seek(OFFSET_HANDOFF_JOINT_COUNT)
            self._shm_mm.write(struct.pack("<i", n_joints))

            self._shm_mm.seek(OFFSET_HANDOFF_POSE_READY)
            self._shm_mm.write_byte(1)
            self._shm_mm.flush()
            logger.info(f"McCoreBridge: Wrote handoff pose: {n_joints} joints")
        else:
            logger.warning("McCoreBridge: No handoff pose available")

        # 2. Write target_action
        action_bytes = self._action_name.encode("utf-8")[:TARGET_ACTION_LEN]
        action_padded = action_bytes.ljust(TARGET_ACTION_LEN, b"\x00")
        self._shm_mm.seek(OFFSET_TARGET_ACTION)
        self._shm_mm.write(action_padded)
        self._shm_mm.flush()

        # 3. Signal ready_for_walk=1
        self._shm_mm.seek(OFFSET_READY_FOR_WALK)
        self._shm_mm.write_byte(1)
        self._shm_mm.seek(OFFSET_PYTHON_STATE)
        self._shm_mm.write(struct.pack("<i", 2))  # done
        self._shm_mm.flush()

        # 4. Poll walk_active
        timeout = self._handoff_timeout_sec
        start_wait = time.perf_counter()
        walk_active_time = None
        while time.perf_counter() - start_wait < timeout:
            self._shm_mm.seek(OFFSET_WALK_ACTIVE)
            if self._shm_mm.read_byte() == 1:
                walk_active_time = time.perf_counter()
                logger.info(f"McCoreBridge: C++ walk_active detected, "
                            f"wait={(walk_active_time - start_wait) * 1000:.2f}ms")
                break
            time.sleep(0.001)

        if walk_active_time is None:
            logger.error(f"McCoreBridge: Timeout waiting for walk_active after {timeout}s")
            self._switch_called = True
            self._pause_publisher()
            return

        # 5. 10ms overlap then pause publisher
        overlap_end = walk_active_time + 0.010
        while time.perf_counter() < overlap_end:
            time.sleep(0.001)

        self._pause_publisher()
        self._switch_called = True
        self._action_start_time = time.monotonic()
        logger.info(f"McCoreBridge: Paused publisher after 10ms overlap, "
                     f"total={(time.perf_counter() - t0) * 1000:.2f}ms")

    def run(self, js: JointState, imu: ImuState):
        """No-op: C++ independently controls the robot."""
        pass

    def exit_check(self) -> bool:
        """Check if we can exit: walk_active priority, then duration."""
        if not self._switch_called or not self._shm_mm:
            return False

        try:
            self._shm_mm.seek(OFFSET_WALK_ACTIVE)
            walk_active = self._shm_mm.read_byte()
        except Exception:
            return False

        # C++ not controlling → safe to exit
        if walk_active == 0:
            if self._cpp_was_active:
                logger.warning("McCoreBridge: C++ yielded control (walk_active=0)")
                self._resume_publisher()
            return True

        # C++ controlling → check duration
        self._cpp_was_active = True
        if self._duration_sec > 0 and self._action_start_time is not None:
            elapsed = time.monotonic() - self._action_start_time
            if elapsed < self._duration_sec:
                return False
            logger.info(f"McCoreBridge: Duration elapsed ({self._duration_sec}s), requesting takeover")
            return self._request_takeover()

        # duration_sec == 0 → no time limit, wait for C++ to stop on its own
        return False

    def _request_takeover(self) -> bool:
        if not self._shm_mm:
            return False

        self._shm_mm.seek(OFFSET_PYTHON_TAKEOVER)
        self._shm_mm.write_byte(1)
        self._shm_mm.flush()

        timeout = 5.0
        start_wait = time.perf_counter()
        while time.perf_counter() - start_wait < timeout:
            self._shm_mm.seek(OFFSET_WALK_ACTIVE)
            if self._shm_mm.read_byte() == 0:
                break
            time.sleep(0.001)
        else:
            logger.error(f"McCoreBridge: Timeout waiting for C++ to yield after {timeout}s")
            return False

        self._resume_publisher()
        return True

    def after_exit(self):
        logger.info("McCoreBridge: after_exit — requesting C++ to yield")
        self._switch_called = False
        self._action_start_time = None

        if self._shm_mm:
            try:
                self._shm_mm.seek(OFFSET_PYTHON_TAKEOVER)
                self._shm_mm.write_byte(1)
                self._shm_mm.flush()
            except Exception as e:
                logger.warning(f"McCoreBridge: Failed to set python_takeover: {e}")

        self._resume_publisher()
        self._cleanup_shm()

    def graceful_shutdown(self, timeout_ms: int = 15000) -> bool:
        """Request C++ to yield control and wait for acknowledgment.
        Called by main.py during framework shutdown.
        """
        if not self._shm_mm:
            return True
        self._shm_mm.seek(OFFSET_PYTHON_TAKEOVER)
        self._shm_mm.write_byte(1)
        self._shm_mm.flush()
        timeout = timeout_ms / 1000.0
        start_wait = time.perf_counter()
        while time.perf_counter() - start_wait < timeout:
            self._shm_mm.seek(OFFSET_WALK_ACTIVE)
            if self._shm_mm.read_byte() == 0:
                logger.info("McCoreBridge: C++ yielded control during graceful shutdown")
                self._resume_publisher()
                return True
            time.sleep(0.001)
        logger.error(f"McCoreBridge: Timeout waiting for C++ to yield after {timeout}s")
        return False

    def shutdown(self):
        self._resume_publisher()
        self._cleanup_shm()

    # ── Private ──

    def _ensure_shm(self) -> bool:
        if self._shm_mm is not None:
            return True

        shm_path = f"/dev/shm{self._shm_name}" if self._shm_name.startswith("/") else f"/dev/shm/{self._shm_name}"

        for attempt in range(20):
            try:
                self._shm_fd = os.open(shm_path, os.O_RDWR)
                self._shm_mm = mmap.mmap(self._shm_fd, 0, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)

                self._shm_mm.seek(OFFSET_PYTHON_RUNNING)
                self._shm_mm.write_byte(1)
                self._shm_mm.flush()

                logger.info(f"McCoreBridge: Attached to {shm_path} (attempt {attempt + 1})")
                return True
            except FileNotFoundError:
                if attempt < 19:
                    time.sleep(0.5)
                else:
                    logger.error(f"McCoreBridge: SHM '{shm_path}' not found after 20 attempts")
                    self._shm_fd = -1
                    self._shm_mm = None
                    return False
            except Exception as e:
                logger.error(f"McCoreBridge: Failed to attach SHM: {e}")
                self._shm_fd = -1
                self._shm_mm = None
                return False
        return False

    def _pause_publisher(self):
        if self._hal:
            try:
                logger.warning(f"McCoreBridge: About to pause HAL publisher")
                self._hal.pause_command_publisher()
                is_paused = self._hal.is_publish_paused()
                logger.warning(f"McCoreBridge: Paused HAL publisher, "
                               f"is_paused={is_paused}")
                if not is_paused:
                    logger.error("McCoreBridge: ERROR - Publisher not paused after pause_command_publisher()!")
            except Exception as e:
                logger.error(f"McCoreBridge: Failed to pause publisher: {e}")
        else:
            logger.error("McCoreBridge: _hal is None, CANNOT pause publisher!")

    def _resume_publisher(self):
        if self._hal:
            try:
                logger.warning(f"McCoreBridge: About to resume HAL publisher")
                self._hal.resume_command_publisher()
                is_paused = self._hal.is_publish_paused()
                logger.warning(f"McCoreBridge: Resumed HAL publisher, "
                               f"is_paused={is_paused}")
                if is_paused:
                    logger.error("McCoreBridge: ERROR - Publisher still paused after resume_command_publisher()!")
            except Exception as e:
                logger.warning(f"McCoreBridge: Failed to resume publisher: {e}")
        else:
            logger.warning("McCoreBridge: _hal is None, cannot resume publisher")

    def _cleanup_shm(self):
        if self._shm_mm:
            try:
                self._shm_mm.seek(OFFSET_PYTHON_RUNNING)
                self._shm_mm.write_byte(0)
                self._shm_mm.flush()
                self._shm_mm.close()
            except Exception:
                pass
            self._shm_mm = None
        if self._shm_fd >= 0:
            try:
                os.close(self._shm_fd)
            except Exception:
                pass
            self._shm_fd = -1
