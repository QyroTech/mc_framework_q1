# -*- coding: utf-8 -*-
"""
Array and path utility helpers for the common layer.
"""
import os

import numpy as np


def ensure_array(name, values, n):
    """Validate that values has at least n elements, return first n as float32 array."""
    if len(values) < n:
        raise RuntimeError(f"{name} length {len(values)} is less than required {n}")
    return np.array(values[:n], dtype=np.float32)


def resolve_path(base_dir, path):
    """Resolve a relative path against a base directory."""
    if not path:
        return ""
    if os.path.isabs(path):
        return path
    return os.path.abspath(os.path.join(base_dir, path))
