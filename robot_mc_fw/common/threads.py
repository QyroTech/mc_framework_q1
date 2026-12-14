# -*- coding: utf-8 -*-
"""
Three-thread model for the framework.
Threads:
  - comm_thread: ROS2 spin_once() for callbacks
  - publish_thread: Read CmdCache and publish via HAL at fixed rate
  - control_thread: Dynamic period, run slot.tick() and scheduler.tick()

Uses nanosecond precision timing to avoid drift and maintain phase lock,
matching the old architecture's high-precision control loop.
"""
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Optional


@dataclass
class ThreadContext:
    """Shared context for all threads (clean architecture style)."""
    stop_flag: threading.Event = field(default_factory=threading.Event)
    publish_tick: Optional[Callable] = None
    control_tick: Optional[Callable] = None
    get_period_ms: Optional[Callable] = None
    comm_tick: Optional[Callable] = None


def comm_thread_func(ctx: ThreadContext):
    """Communication thread: spin ROS2 callbacks."""
    while not ctx.stop_flag.is_set():
        try:
            ctx.comm_tick()
        except Exception:
            if ctx.stop_flag.is_set():
                break
            raise
        # Yield CPU to prevent starving control/publish threads.
        # Without this, spin_once returns immediately and the loop
        # burns an entire core on ARM hardware.
        time.sleep(0.002)


def publish_thread_func(ctx: ThreadContext, period_ms: int = 2):
    """Publish thread: read CmdCache and publish via HAL at fixed rate.

    Uses nanosecond precision timing with phase accumulation to avoid drift.
    """
    period_ns = period_ms * 1_000_000  # Convert ms to ns
    next_wake_ns = time.monotonic_ns()

    while not ctx.stop_flag.is_set():
        try:
            ctx.publish_tick()
        except Exception:
            if ctx.stop_flag.is_set():
                break
            raise

        # Phase accumulation: always add period to previous wake time
        next_wake_ns += period_ns
        now_ns = time.monotonic_ns()
        sleep_ns = next_wake_ns - now_ns

        if sleep_ns > 0:
            time.sleep(sleep_ns / 1_000_000_000.0)
        else:
            # Overrun: advance to next phase-aligned wake time.
            # This preserves phase lock even after missed deadlines —
            # unlike resetting to now(), which loses all accumulated phase.
            overruns = (-sleep_ns) // period_ns + 1
            next_wake_ns += overruns * period_ns


def control_thread_func(ctx: ThreadContext):
    """Control thread: run slot.tick() and scheduler.tick() with dynamic period.

    Uses nanosecond precision timing with phase accumulation to avoid drift.
    Detects period changes (runner swaps) and resets phase at boundaries,
    while preserving phase lock within a stable period.
    """
    next_wake_ns = time.monotonic_ns()
    last_period_ms = -1  # sentinel: force first-iteration reset

    while not ctx.stop_flag.is_set():
        try:
            ctx.control_tick()
        except Exception:
            if ctx.stop_flag.is_set():
                break
            raise

        period_ms = ctx.get_period_ms()
        period_ns = period_ms * 1_000_000  # Convert ms to ns

        if period_ms != last_period_ms:
            # Period changed (runner swap) — reset phase to now.
            # This prevents stale next_wake from the old period causing
            # a multi-millisecond drift at the start of a new runner.
            next_wake_ns = time.monotonic_ns()
            last_period_ms = period_ms

        # Phase accumulation: always add period to previous wake time
        next_wake_ns += period_ns
        now_ns = time.monotonic_ns()
        sleep_ns = next_wake_ns - now_ns

        if sleep_ns > 0:
            time.sleep(sleep_ns / 1_000_000_000.0)
        else:
            # Overrun: advance to next phase-aligned wake time.
            # This preserves phase lock even after missed deadlines —
            # unlike resetting to now(), which loses all accumulated phase.
            overruns = (-sleep_ns) // period_ns + 1
            next_wake_ns += overruns * period_ns
