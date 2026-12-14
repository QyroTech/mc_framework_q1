#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
External process runner that delegates control to mc_core_q1 via shared memory.

When this runner is active, it sets ready_for_walk=True in /dev/shm/mc_state
so the C++ mc_core_q1 process detects it in < 1ms and starts walk_run.
"""

import time

import mmap
import os

import yaml
from loguru import logger
from robot_mc_fw.entities.runner_base import RunnerBase

# POSIX shared memory constants (must match C++ SharedState struct)
# shm_open("/mc_state") creates /dev/shm/mc_state
# Python os.open needs the full filesystem path, not the shm name
SHM_PATH = "/dev/shm/mc_state"
SHM_SIZE = 4096
OFFSET_READY_FOR_WALK = 0
OFFSET_PYTHON_RUNNING = 1
OFFSET_PYTHON_STATE = 4
OFFSET_WALK_ACTIVE = 8
OFFSET_PYTHON_TAKEOVER = 9
OFFSET_HANDOFF_POSE_READY = 10
OFFSET_HANDOFF_JOINT_COUNT = 12
OFFSET_HANDOFF_NAMES = 16              # 22 joints × 32 bytes each = 704 bytes
OFFSET_HANDOFF_POSITIONS = 720          # 16 + 704 = 720 (22 floats × 4 bytes = 88 bytes)
OFFSET_TARGET_ACTION = 808              # 720 + 88 = 808 (32 bytes, null-terminated action name)
HANDOFF_MAX_JOINTS = 22
HANDOFF_NAME_LEN = 32
TARGET_ACTION_LEN = 32


class McCoreRunner(RunnerBase):
    """
    Runner that delegates motion control to mc_core_q1 C++ process.

    Uses POSIX shared memory (/dev/shm/mc_state) to signal mc_core_q1
    via atomic flags. Much faster than ROS2 service calls (< 1ms vs ~50-100ms).
    """

    def __init__(self, publish_fn=None):
        super().__init__(publish_fn)
        self._action_name = "walk_run"
        self._shm_fd = -1
        self._shm_mm = None
        self._switch_called = False
        self._cpp_was_active = False  # Tracks if C++ walk_run was ever active
        self._action_start_time = None  # When pre_run_once() completed (C++ took over)
        self._duration_sec = 0.0  # Configured duration from YAML, 0 = no limit

    def configure(self, cfg=None):
        """Load config from typed McCoreBridgeConfig or raw YAML file."""
        cfg_path = None
        if cfg is not None:
            cfg_path = getattr(cfg, 'cfg_path', None)
        if not cfg_path:
            logger.info("[McCoreRunner] No cfg_path, using defaults")
            return

        cfg_path = os.path.abspath(cfg_path)
        if not os.path.isfile(cfg_path):
            logger.warning(f"[McCoreRunner] Config file not found: {cfg_path}")
            return

        with open(cfg_path, "r", encoding="utf-8") as f:
            yaml_cfg = yaml.safe_load(f) or {}

        params = yaml_cfg.get("params", {})
        self._action_name = params.get("action_name", self._action_name)
        self._duration_sec = float(params.get("duration_sec", 0.0))

        logger.info(f"[McCoreRunner] Configured: action={self._action_name}, duration={self._duration_sec}s")

    def pre_init(self):
        """Prepare resources before init. (Legacy hook - not called in clean arch)"""
        logger.info("[McCoreRunner] pre_init (legacy hook, ignored in clean architecture)")

    def init(self):
        """Attach to shared memory segment /dev/shm/mc_state."""
        # NOTE: TransitionTask.init() is a no-op, so this is never called
        # by the framework. Real init happens lazily in pre_run_once().
        logger.info("[McCoreRunner] init (no-op, lazy init in pre_run_once)")

    def _ensure_shm(self):
        """Lazy-init shared memory connection. Called from pre_run_once()."""
        if self._shm_mm is not None:
            return True

        logger.info("[McCoreRunner] Lazy-init: attaching to shared memory")
        max_retries = 20
        for attempt in range(max_retries):
            try:
                flags = os.O_RDWR
                self._shm_fd = os.open(SHM_PATH, flags)
                # Read actual file size (set by C++ ftruncate(sizeof(SharedState)))
                stat = os.fstat(self._shm_fd)
                actual_size = stat.st_size
                logger.info(f"[McCoreRunner] shm file size: {actual_size} bytes")
                # Map with length=0 to map the entire file
                self._shm_mm = mmap.mmap(
                    self._shm_fd, 0,
                    mmap.MAP_SHARED,
                    mmap.PROT_READ | mmap.PROT_WRITE
                )
                # Signal that Python side is running
                self._shm_mm.seek(OFFSET_PYTHON_RUNNING)
                self._shm_mm.write_byte(1)
                self._shm_mm.flush()
                logger.info(f"[McCoreRunner] Attached to shared memory: {SHM_PATH} "
                           f"(size={actual_size}, attempt {attempt+1})")
                return True
            except FileNotFoundError:
                if attempt < max_retries - 1:
                    logger.warning(f"[McCoreRunner] Shared memory not found, retrying in 0.5s... "
                                 f"(attempt {attempt+1}/{max_retries})")
                    time.sleep(0.5)
                else:
                    logger.error(f"[McCoreRunner] Shared memory '{SHM_PATH}' not found after {max_retries} attempts "
                               "- is mc_core_q1 running? It creates /dev/shm/mc_state")
                    self._shm_fd = -1
                    self._shm_mm = None
                    return False
            except Exception as e:
                logger.error(f"[McCoreRunner] Failed to attach shared memory: {e}")
                self._shm_fd = -1
                self._shm_mm = None
                return False
        return False

    def pre_run_once(self, js, imu):
        """Signal C++ to start walk_run via shared memory.

        Handoff sequence:
        1. Write Python's last command pose (names + positions) into shared memory
        2. Signal ready_for_walk (Python publisher keeps running)
        3. Wait for C++ walk_active confirmation (C++ is now publishing handoff pose via PD)
        4. Keep Python publisher running for 10ms overlap to bridge transition
        5. Pause Python publisher thread

        C++ uses the handoff pose to immediately publish PD commands matching
        Python's last command, keeping the robot stable until RL inference is ready.
        The 10ms overlap ensures no gap in commands during the handoff window.
        """
        import time
        import struct
        t0 = time.perf_counter()

        # Lazy-init shared memory (TransitionTask.init() is a no-op)
        if not self._ensure_shm():
            logger.error("[McCoreRunner] Cannot signal — shared memory not attached")
            return

        # ── 1. Write handoff pose from Python's last command ──
        handoff_data = self._collect_handoff_pose()
        if handoff_data:
            names, positions = handoff_data
            n_joints = min(len(positions), HANDOFF_MAX_JOINTS)

            # Write joint names (fixed-length 32 bytes each, null-padded)
            for i in range(n_joints):
                name_bytes = names[i].encode('utf-8')[:HANDOFF_NAME_LEN]
                # Pad with null bytes to exactly HANDOFF_NAME_LEN
                name_padded = name_bytes.ljust(HANDOFF_NAME_LEN, b'\x00')
                offset = OFFSET_HANDOFF_NAMES + i * HANDOFF_NAME_LEN
                self._shm_mm.seek(offset)
                self._shm_mm.write(name_padded)

            # Write positions (float32 array)
            self._shm_mm.seek(OFFSET_HANDOFF_POSITIONS)
            self._shm_mm.write(struct.pack(f'<{n_joints}f', *positions[:n_joints]))

            # Write joint count
            self._shm_mm.seek(OFFSET_HANDOFF_JOINT_COUNT)
            self._shm_mm.write(struct.pack('<i', n_joints))

            # Set handoff_pose_ready flag (must be LAST, acts as memory barrier)
            self._shm_mm.seek(OFFSET_HANDOFF_POSE_READY)
            self._shm_mm.write_byte(1)
            self._shm_mm.flush()

            logger.warning(f"[McCoreRunner] Wrote handoff pose: {n_joints} joints, "
                          f"first_pos={positions[0]:.4f}, first_name={names[0]}")
        else:
            logger.warning("[McCoreRunner] No handoff pose available — C++ will use current joint positions")

        t_handoff = time.perf_counter()

        # ── 1.5. Write target action name to shared memory ──
        # C++ reads this instead of hardcoding "walk_run"
        action_bytes = self._action_name.encode('utf-8')[:TARGET_ACTION_LEN]
        action_padded = action_bytes.ljust(TARGET_ACTION_LEN, b'\x00')
        self._shm_mm.seek(OFFSET_TARGET_ACTION)
        self._shm_mm.write(action_padded)
        self._shm_mm.flush()
        logger.warning(f"[McCoreRunner] Wrote target action: {self._action_name}")

        # ── 2. Signal C++ to start walk_run (publisher keeps running!) ──
        # Set ready_for_walk = True (offset 0)
        self._shm_mm.seek(OFFSET_READY_FOR_WALK)
        self._shm_mm.write_byte(1)
        self._shm_mm.flush()
        t1 = time.perf_counter()

        # Set python_state = 2 (done)
        self._shm_mm.seek(OFFSET_PYTHON_STATE)
        self._shm_mm.write(struct.pack('<i', 2))
        self._shm_mm.flush()
        t2 = time.perf_counter()

        logger.warning(f"[McCoreRunner] pre_run_once — signaled ready for: {self._action_name}, "
                      f"timestamp={t0:.6f}, publisher STILL RUNNING")

        # ── 3. Poll for walk_active flag — C++ confirms walk_run started ──
        timeout = 5.0
        start_wait = time.perf_counter()
        walk_active_time = None
        while time.perf_counter() - start_wait < timeout:
            self._shm_mm.seek(OFFSET_WALK_ACTIVE)
            if self._shm_mm.read_byte() == 1:
                walk_active_time = time.perf_counter()
                logger.info(f"[McCoreRunner] C++ walk_active detected, wait_time={(walk_active_time-start_wait)*1000:.2f}ms")
                break
            time.sleep(0.001)  # 1ms poll interval

        if walk_active_time is None:
            logger.error("[McCoreRunner] Timeout waiting for walk_active after 5s")
            self._switch_called = True
            # Still pause publisher on timeout
            hal = self.hal()
            if hal:
                hal.pause_command_publisher()
            return

        # ── 4. Keep publishing for 10ms overlap to bridge the handoff smoothly ──
        overlap_ms = 10.0
        overlap_end = walk_active_time + overlap_ms / 1000.0
        while time.perf_counter() < overlap_end:
            time.sleep(0.001)  # 1ms sleep, publisher thread keeps firing

        t_pause = time.perf_counter()
        actual_overlap = (t_pause - walk_active_time) * 1000

        hal = self.hal()
        if hal:
            hal.pause_command_publisher()
            logger.warning(f"[McCoreRunner] pre_run_once — paused publisher after {actual_overlap:.1f}ms overlap")

        self._switch_called = True
        self._action_start_time = time.monotonic()  # Record when C++ took over
        t3 = time.perf_counter()
        logger.warning(f"[HANDOFF] TIMING: handoff_pose={(t_handoff-t0)*1000:.2f}ms, "
                      f"shm_write={(t1-t_handoff)*1000:.2f}ms, "
                      f"state_write={(t2-t1)*1000:.2f}ms, "
                      f"wait_walk_active={(walk_active_time-start_wait)*1000:.2f}ms, "
                      f"overlap={actual_overlap:.1f}ms, "
                      f"total={(t3-t0)*1000:.2f}ms, timestamp={t3:.6f}")

    def _collect_handoff_pose(self):
        """Collect Python's last command state for handoff to C++.

        Returns: (names, positions) tuple or None if unavailable.
        Names are ordered to match C++ action_seq (the joint ordering C++ expects).
        """
        hal = self.hal()
        if not hal:
            return None

        # Read current joint state from HAL sensor buffer
        js = hal.joint_state_buffer().read()
        if not js or js.count == 0:
            logger.warning("[McCoreRunner] No joint state available, cannot collect handoff pose")
            return None

        names = []
        positions = []
        for i in range(js.count):
            names.append(js.name[i])
            positions.append(float(js.position[i]))

        logger.info(f"[McCoreRunner] Collected handoff pose: {len(names)} joints from joint state")
        return (names, positions)

    def _pause_robot_publisher(self):
        """Pause the Robot's command publisher thread before handoff.

        We only need to pause (not stop) the publisher thread to prevent
        dual-publisher conflict. The thread stays alive but skips publishing.
        This allows resume_command_publisher() to work correctly later.
        """
        try:
            hal = self.hal()
            if hal:
                hal.pause_command_publisher()
                logger.info("[McCoreRunner] Paused Robot command publisher thread")
        except Exception as e:
            logger.warning(f"[McCoreRunner] Failed to pause Robot publisher: {e}")

    def _resume_robot_publisher(self):
        """Resume the Robot's command publisher via HAL."""
        try:
            hal = self.hal()
            if hal:
                hal.resume_command_publisher()
                logger.info("[McCoreRunner] Resumed Robot command publisher")
        except Exception as e:
            logger.warning(f"[McCoreRunner] Failed to resume Robot publisher: {e}")

    def run(self, js, imu):
        """No-op: mc_core_q1 handles control independently."""
        pass

    def enter_check(self) -> bool:
        """Always ready to enter."""
        return True

    def exit_check(self) -> bool:
        """Check if C++ has yielded control back to Python.

        When C++ yields (walk_active goes from 1 → 0), we signal the
        framework to transition away from MC_CORE_WALK_RUN. The framework
        will then process target_action (e.g. LIE_FACE_UP set by shutdown_handler).

        The publisher is resumed here so there's no gap in commands between
        McCoreRunner exiting and the next runner (e.g. lie_down) starting.

        If target_action is a Python-only action (not supported by C++),
        proactively request takeover so Python can execute it, BUT only
        after the configured duration has elapsed.
        """
        if not self._switch_called or not self._shm_mm:
            return False

        # Check if configured duration has elapsed
        duration_elapsed = True
        if self._duration_sec > 0 and self._action_start_time is not None:
            elapsed = time.monotonic() - self._action_start_time
            if elapsed < self._duration_sec:
                duration_elapsed = False
                # Duration not yet reached, don't exit early
                # (unless C++ yields control on its own)

        # Check if target_action is a Python-only action
        target_action = ""
        # Note: In clean architecture, target action is managed by scheduler, not runner
        # For now, we rely on duration-based exit
        action_ctx = None  # No longer available in clean architecture
        if action_ctx:
            target_action = action_ctx.target_action
            # C++ only supports these actions; others are Python-only
            cpp_actions = {"walk_run", "blind_terrain", "wbc"}
            if target_action and target_action not in cpp_actions and target_action != self._action_name:
                # Target is a Python action, but only take over if duration elapsed
                if duration_elapsed:
                    logger.warning(f"[McCoreRunner] target_action '{target_action}' is Python-only and duration elapsed, requesting takeover")
                    return self.request_takeover()
                else:
                    # Duration not elapsed yet, don't trigger exit
                    pass

        # Track whether C++ was ever active (walk_active == 1)
        try:
            self._shm_mm.seek(OFFSET_WALK_ACTIVE)
            walk_active = self._shm_mm.read_byte()
        except Exception:
            return False

        if walk_active == 1:
            self._cpp_was_active = True
            return False

        # walk_active == 0 now
        if self._cpp_was_active:
            logger.warning("[McCoreRunner] exit_check: C++ yielded control (walk_active=0), "
                          "transitioning away from MC_CORE_WALK_RUN")
            # Resume publisher so robot gets commands during transition
            self._resume_robot_publisher()
            return True

        return False

    def request_takeover(self):
        """Request C++ to yield control back to Python.

        This is called when Python needs to take over (e.g. to do lie_down).
        Sets python_takeover flag, waits for C++ to set walk_active=false,
        then resumes Python publisher.
        """
        if not self._shm_mm:
            logger.warning("[McCoreRunner] Cannot request takeover — shared memory not attached")
            return False

        # Set python_takeover flag
        self._shm_mm.seek(OFFSET_PYTHON_TAKEOVER)
        self._shm_mm.write_byte(1)
        self._shm_mm.flush()
        logger.warning("[McCoreRunner] Takeover requested — waiting for C++ to yield")

        # Poll for walk_active to become false
        timeout = 5.0
        start_wait = time.perf_counter()
        while time.perf_counter() - start_wait < timeout:
            self._shm_mm.seek(OFFSET_WALK_ACTIVE)
            if self._shm_mm.read_byte() == 0:
                logger.warning("[McCoreRunner] C++ yielded control — walk_active=false")
                break
            time.sleep(0.001)  # 1ms poll interval
        else:
            logger.error(f"[McCoreRunner] Timeout waiting for C++ to yield after {timeout}s")
            return False

        # Resume Python publisher
        hal = self.hal()
        if hal:
            hal.resume_command_publisher()
            logger.warning("[McCoreRunner] Resumed Python publisher after takeover")

        return True

    def after_exit(self):
        """Cleanup after runner exits.

        Set python_takeover flag so C++ knows to stop publishing and yield control.
        This is critical for the reverse handoff: C++ stays resident in wait mode,
        ready for Python to reconnect later.
        """
        logger.info("[McCoreRunner] after_exit — requesting C++ to yield control")
        self._switch_called = False
        self._action_start_time = None  # Reset start time for next activation

        # Set python_takeover flag BEFORE cleanup so C++ sees it
        if self._shm_mm:
            try:
                self._shm_mm.seek(OFFSET_PYTHON_TAKEOVER)
                self._shm_mm.write_byte(1)
                self._shm_mm.flush()
                logger.warning("[McCoreRunner] Set python_takeover flag — C++ will stop publishing")
            except Exception as e:
                logger.warning(f"[McCoreRunner] Failed to set python_takeover: {e}")

        self._resume_robot_publisher()
        self._cleanup_shm()

    def shutdown(self):
        """Final cleanup."""
        logger.info("[McCoreRunner] shutdown")
        self._resume_robot_publisher()
        self._cleanup_shm()

    def _cleanup_shm(self):
        """Close shared memory mapping."""
        if self._shm_mm:
            try:
                # Reset python_running flag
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
