# -*- coding: utf-8 -*-
"""
Cached command implementation
Maps to C++ src/adapters/cached_cmd.cpp
"""
import threading

import numpy as np

from ..common.icmd_cache import ICmdCache
from ..entities.types import CmdData


class CmdCache(ICmdCache):
    """
    Thread-safe command cache using double-buffering.

    Write thread writes commands, publish thread reads them.
    All buffers pre-allocated — zero allocation in hot path.
    """

    def __init__(self):
        self._buffer_a = CmdData()
        self._buffer_b = CmdData()
        self._read_buffer = self._buffer_a
        self._write_buffer = self._buffer_b
        self._lock = threading.Lock()
        # Pre-allocated result for read() — avoids allocation in publish thread
        self._read_result = CmdData()

    def write(self, cmd: CmdData):
        """Write command to cache (called by control thread).

        Copies numpy arrays into the write buffer, then swaps pointers.
        After swap, _read_buffer points to the newly-written buffer and is
        stable until the next write(). The publish thread reads this directly
        via read_buffer() — no intermediate copy needed.
        """
        with self._lock:
            n = cmd.count
            self._write_buffer.count = n
            self._write_buffer.position[:n] = cmd.position[:n]
            self._write_buffer.kp[:n] = cmd.kp[:n]
            self._write_buffer.kd[:n] = cmd.kd[:n]
            self._write_buffer.effort[:n] = cmd.effort[:n]

            # Swap read/write pointers (O(1) — no copy)
            self._read_buffer, self._write_buffer = self._write_buffer, self._read_buffer

    def read_buffer(self) -> CmdData:
        """Return the current read buffer directly — zero copy.

        After write() swaps pointers, _read_buffer is stable until the
        next write(). The publish thread reads and publishes before the
        next read_buffer() call, so no tearing can occur.

        Path: _read_buffer → ROS2 msg  (1 copy, no intermediate buffer)
        """
        with self._lock:
            return self._read_buffer

    def read(self) -> CmdData:
        """Read latest command from cache (backward-compatible path).

        Copies from _read_buffer into a pre-allocated _read_result under
        lock. Use read_buffer() on the hot path instead.
        """
        with self._lock:
            result = self._read_result
            result.count = self._read_buffer.count
            n = result.count
            if n > 0:
                result.position[:n] = self._read_buffer.position[:n]
                result.kp[:n] = self._read_buffer.kp[:n]
                result.kd[:n] = self._read_buffer.kd[:n]
                result.effort[:n] = self._read_buffer.effort[:n]
            return result
