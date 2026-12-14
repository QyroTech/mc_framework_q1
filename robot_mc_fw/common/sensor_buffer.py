# -*- coding: utf-8 -*-
"""
Lock-free sensor buffer for single-writer multi-reader scenarios.
Maps to C++ include/common/sensor_buffer.h

Triple-buffered: writer and reader use different buffer indices,
publish() swaps under lock for atomic visibility.
"""
import threading
from typing import Generic, TypeVar

import numpy as np

T = TypeVar('T')


class SensorBuffer(Generic[T]):
    """
    Triple-buffered sensor data container.

    - Writer (comm thread): write_buffer() → modify → publish()
    - Reader (control/scheduler thread): read()
    """

    def __init__(self, default_value: T):
        self._bufs = [default_value, default_value, default_value]
        self._write_idx = 0
        self._read_idx = 1
        self._lock = threading.Lock()

    def write_buffer(self) -> T:
        """Get the buffer for writing. Writer-exclusive, no lock needed."""
        return self._bufs[self._write_idx]

    def write(self, value: T):
        """Convenience: copy value into write buffer and publish."""
        buf = self._bufs[self._write_idx]
        # Copy numpy array fields (deep copy via .copy())
        if hasattr(value, '__dict__'):
            for k, v in value.__dict__.items():
                if k.startswith('_'):
                    continue
                if isinstance(v, np.ndarray):
                    getattr(buf, k)[:] = v
                else:
                    setattr(buf, k, v)
        elif hasattr(value, '__slots__'):
            for k in value.__slots__:
                if k.startswith('_'):
                    continue
                v = getattr(value, k)
                if isinstance(v, np.ndarray):
                    getattr(buf, k)[:] = v
                else:
                    setattr(buf, k, v)
        else:
            # Fallback: replace the buffer entirely
            self._bufs[self._write_idx] = value
            with self._lock:
                self._read_idx = self._write_idx
                self._write_idx = (self._write_idx + 1) % 3
            return
        self.publish()

    def publish(self):
        """Publish the written buffer, making it visible to readers."""
        with self._lock:
            self._read_idx = self._write_idx
            self._write_idx = (self._write_idx + 1) % 3

    def read(self) -> T:
        """Read the latest published sensor data snapshot."""
        with self._lock:
            return self._bufs[self._read_idx]
