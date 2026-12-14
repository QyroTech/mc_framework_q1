# -*- coding: utf-8 -*-
"""
Action scheduler — thin orchestration layer.
Maps to C++ src/use_cases/action_scheduler.cpp

Composes: TransitionValidator + ActionSequencer + RunnerFactory + PreloadPool + Slot
"""
import threading
import time
from typing import Optional

from loguru import logger

from ..common.config_types import (
    TransitionRules, SequenceMap, ActionSlotsMap, SlotDef,
)
from ..common.hal_interface import HalInterface
from ..common.icmd_cache import ICmdCache
from ..entities.types import JointState, ImuState
from ..entities.runner_base import RunnerBase
from .transition_validator import TransitionValidator
from .action_sequencer import ActionSequencer
from .runner_factory import RunnerFactory
from .preload_pool import PreloadPool
from .slot import Slot


class ActionScheduler:
    """
    Top-level action scheduling orchestrator.

    Control thread calls tick() each frame to:
    1. Check for pending action requests
    2. Validate transitions
    3. Get/create runners
    4. Swap runners in the slot

    Sequence auto-advancement: when slot is done and sequence is active,
    advance to the next step automatically.
    """

    def __init__(
        self,
        rules: TransitionRules,
        sequences: SequenceMap,
        slots: ActionSlotsMap,
        cmd_cache: ICmdCache,
        hal: HalInterface,
    ):
        self._validator = TransitionValidator(rules)
        self._sequencer = ActionSequencer(sequences)
        self._factory = RunnerFactory(hal, cmd_cache, request_action_fn=self.request_action)
        self._preload_pool = PreloadPool()
        self._hal = hal
        self._slot = Slot(0, "main")
        self._slots_config = slots

        # State
        self._current_action: str = ""
        self._transitioning: bool = False
        self._step_started_at: float = 0.0  # monotonic timestamp of last successful transition
        self._last_force_continue_log: float = 0.0  # throttle force-continue log to ~1Hz

        # Thread-safe request queue
        self._request_mutex = threading.Lock()
        self._pending_action: str = ""
        self._has_pending: bool = False

    # ── Public API ──

    def request_action(self, action_name: str):
        """Thread-safe: any thread can request an action switch."""
        with self._request_mutex:
            self._pending_action = action_name
            self._has_pending = True
            logger.info(f"Scheduler: action requested via queue: {action_name}")

    def tick(self) -> bool:
        """
        Control thread: check requests → validate → transition.
        Returns True if a transition happened.
        """
        # 1. Check internal request queue
        target = ""
        with self._request_mutex:
            if self._has_pending:
                target = self._pending_action
                self._has_pending = False
                self._pending_action = ""

        # 2. Has request → validate and transition
        if target:
            logger.info(f"Scheduler: processing request for action={target}")

            if self._current_action == target:
                logger.info(f"Scheduler: already running {target}, ignoring duplicate")
                return False

            if not self._validator.is_transition_allowed(self._current_action, target):
                logger.warning(f"Scheduler: transition {self._current_action} → {target} not allowed")
                return False

            return self._do_transition(target)

        # 3. No request → check sequence auto-advance
        # Guard: only auto-advance when a first transition has already succeeded
        # (_current_action is non-empty). Without this, the control thread can
        # race with start_sequence's initial transition on the main thread.
        if self._sequencer.is_active() and self._current_action and self._slot.is_current_done():
            # Check if the configured duration_sec has elapsed for this step.
            # If not, force-continue the current runner (reset its done flag).
            duration_sec = self._sequencer.current_duration_sec()
            if duration_sec > 0 and self._step_started_at > 0:
                elapsed = time.monotonic() - self._step_started_at
                if elapsed < duration_sec:
                    now = time.monotonic()
                    if now - self._last_force_continue_log >= 1.0:
                        logger.debug(
                            f"Scheduler: step {self._current_action} done early "
                            f"({elapsed:.1f}s < {duration_sec:.1f}s), force-continuing"
                        )
                        self._last_force_continue_log = now
                    self._slot.reset_done()
                    current_runner = self._slot.current_runner()
                    if current_runner is not None:
                        current_runner.reset_exit()
                    return False

            # Peek at the next action WITHOUT advancing the step counter.
            # Only call advance() after a successful transition so that
            # failed transitions are not silently skipped.
            next_action = self._sequencer.peek_next_action()
            if next_action:
                if next_action == self._current_action:
                    # end_action is same as current — reset done flag, keep running
                    logger.info(f"Scheduler: sequence end_action={next_action} "
                                f"already running, continuing")
                    self._sequencer.advance()  # consume the step
                    self._slot.reset_done()
                    current_runner = self._slot.current_runner()
                    if current_runner is not None:
                        current_runner.reset_exit()
                else:
                    logger.info(f"Scheduler: sequence auto-advance "
                                f"{self._current_action} → {next_action}")
                    ok = self._do_transition(next_action)
                    if ok:
                        self._sequencer.advance()  # commit step only on success
                    else:
                        logger.error(
                            f"Scheduler: auto-advance to {next_action} FAILED, "
                            f"stopping sequence (runner stayed on {self._current_action})"
                        )
                        self._sequencer.stop()
            return True

        return False

    def preload_runners(self):
        """Pre-load all runners at startup."""
        logger.info("Scheduler: preloading all runners...")

        for action_name, slot_list in self._slots_config.items():
            if not slot_list:
                continue
            slot_def = slot_list[0]

            try:
                runner = self._factory.create_runner(slot_def, action_name)
                if runner:
                    self._preload_pool.preload(action_name, runner)
            except Exception as e:
                logger.error(f"Scheduler: failed to preload runner for {action_name}: {e}")

        logger.info(f"Scheduler: preloaded {self._preload_pool.size()} runners")

    def start_sequence(self, seq_name: str) -> bool:
        """Start a named sequence.

        Uses request_action() to defer the first transition to the control
        thread, avoiding a race between the caller thread and the control
        thread's tick() which also drives auto-advance.
        """
        first_action = self._sequencer.start(seq_name)
        if not first_action:
            return False
        self.request_action(first_action)
        return True

    def stop_sequence(self):
        """Stop the current sequence."""
        self._sequencer.stop()

    # ── Queries ──

    def current_action(self) -> str:
        return self._current_action

    def is_transitioning(self) -> bool:
        return self._transitioning

    def slot(self) -> Slot:
        return self._slot

    def get_period_ms(self, slot_name: str) -> int:
        """Get the configured period for a slot."""
        slot_list = self._slots_config.get(slot_name)
        if not slot_list:
            return 1
        return slot_list[0].period_ms

    # ── Private ──

    def _do_transition(self, target_action: str) -> bool:
        """Execute a transition to the target action."""
        self._transitioning = True

        # 1. Get runner (prefer preloaded, fallback to dynamic creation)
        runner = self._preload_pool.acquire(target_action)
        if runner is None:
            logger.info(f"Scheduler: runner not preloaded for {target_action}, creating dynamically")
            slot_list = self._slots_config.get(target_action)
            if not slot_list:
                logger.error(f"Scheduler: no slot config for action={target_action}")
                self._transitioning = False
                return False
            runner = self._factory.create_runner(slot_list[0], target_action)

        if runner is None:
            logger.error(f"Scheduler: failed to acquire runner for {target_action}")
            self._transitioning = False
            return False

        # 2. Wait for joint state
        js = self._wait_for_joint_state(timeout_ms=10000)
        if js is None:
            logger.error(f"Scheduler: no JointState, abort → {target_action}")
            self._transitioning = False
            return False

        imu = self._hal.imu_state_buffer().read() if self._hal else ImuState()

        # 3. Stop old runner BEFORE pre_run_once on new runner
        old_runner = self._slot.current_runner()
        if old_runner is not None:
            logger.info(f"Scheduler: stopping old runner: {old_runner.name()}")
            old_runner.after_exit()

        # 4. pre_run_once — capture current sensor state
        logger.info(f"Scheduler: pre_run_once for {target_action} — js.count={js.count}")
        try:
            runner.pre_run_once(js, imu)
        except Exception as e:
            logger.error(f"Scheduler: pre_run_once FAILED for {target_action}: {e}")
            self._transitioning = False
            return False

        # 5. Swap runner in slot
        period_ms = self.get_period_ms(target_action)
        ok = self._slot.swap_runner(runner, period_ms)

        if ok:
            self._current_action = target_action
            self._step_started_at = time.monotonic()
            logger.info(f"Scheduler: transition complete → {target_action}")
        else:
            logger.error(f"Scheduler: failed to swap runner for {target_action}")

        self._transitioning = False
        return ok

    def _wait_for_joint_state(self, timeout_ms: int = 10000) -> Optional[JointState]:
        """Wait for valid joint state from HAL sensor buffer."""
        deadline = time.monotonic() + timeout_ms / 1000.0
        while time.monotonic() < deadline:
            js = self._hal.joint_state_buffer().read() if self._hal else JointState()
            if js.count > 0:
                return js
            time.sleep(0.01)
        return None
