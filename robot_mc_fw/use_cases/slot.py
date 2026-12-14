# -*- coding: utf-8 -*-
"""
Action slot.
Maps to C++ src/use_cases/slot.cpp

Holds the current runner. Control thread calls tick(),
scheduler thread calls swap_runner().
"""
import threading
from typing import Optional

from loguru import logger

from ..entities.runner_base import RunnerBase
from ..entities.types import JointState, ImuState


class Slot:
    """
    Action slot — holds and manages the current runner.

    - Control thread calls tick(js, imu) each frame
    - Scheduler thread calls swap_runner(runner, period_ms)
    """

    def __init__(self, slot_id: int = 0, name: str = "main"):
        self._slot_id = slot_id
        self._name = name
        self._runner_mutex = threading.Lock()
        self._current_runner: Optional[RunnerBase] = None
        self._period_ms: int = 1
        self._done_flag: bool = True  # Start as done (no runner)

    def tick(self, js: JointState, imu: ImuState):
        """Control thread: run the current runner.

        Copy the runner reference under lock, then release the lock
        before calling run(). This prevents lock convoy with the
        scheduler thread calling swap_runner() or current_runner().
        """
        with self._runner_mutex:
            runner = self._current_runner
            if runner is None or self._done_flag:
                return

        # Run outside the lock — old architecture pattern
        runner.run(js, imu)

        # Check if done — stop calling run/exit_check afterwards
        if runner.exit_check():
            with self._runner_mutex:
                self._done_flag = True

    def swap_runner(self, new_runner: Optional[RunnerBase], new_period_ms: int) -> bool:
        """
        Scheduler thread: swap the current runner.

        Caller must have already called after_exit() on the old runner
        (via current_runner()) BEFORE pre_run_once() on the new runner,
        so that after_exit cannot overwrite the new runner's initial command.
        """
        with self._runner_mutex:
            # Detach current runner (after_exit already called by caller)
            if self._current_runner is not None:
                logger.info(f"Slot[{self._slot_id}] detaching runner: {self._current_runner.name()}")
                self._current_runner = None

            # Start new runner
            if new_runner is not None:
                new_runner.clear_interrupt()
                logger.info(f"Slot[{self._slot_id}] starting runner: {new_runner.name()} "
                            f"(period={new_period_ms} ms)")
                self._current_runner = new_runner
                self._period_ms = new_period_ms
                self._done_flag = False
                return True

            self._done_flag = True
            return True

    def is_current_done(self) -> bool:
        return self._done_flag

    def reset_done(self):
        """Reset done flag so the current runner keeps executing (e.g., end_action hold)."""
        self._done_flag = False

    def period_ms(self) -> int:
        return self._period_ms

    def current_action_name(self) -> str:
        with self._runner_mutex:
            if self._current_runner:
                return self._current_runner.name()
            return ""

    def is_idle(self) -> bool:
        with self._runner_mutex:
            return self._current_runner is None

    def current_runner(self) -> Optional[RunnerBase]:
        with self._runner_mutex:
            return self._current_runner

    def request_interrupt(self):
        with self._runner_mutex:
            if self._current_runner:
                self._current_runner.request_interrupt()
