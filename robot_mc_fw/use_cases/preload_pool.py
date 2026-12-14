# -*- coding: utf-8 -*-
"""
Runner preload pool.
Maps to C++ src/use_cases/preload_pool.cpp

Pure storage — no factory logic, no external dependencies.
"""
from typing import Dict, Optional

from loguru import logger

from ..entities.runner_base import RunnerBase


class PreloadPool:
    """Pre-loaded runner storage. Runners are loaded at startup to avoid blocking control thread."""

    def __init__(self):
        self._pool: Dict[str, RunnerBase] = {}

    def preload(self, action_name: str, runner: RunnerBase):
        """Store a pre-loaded runner."""
        self._pool[action_name] = runner
        logger.debug(f"PreloadPool: preloaded runner for '{action_name}'")

    def acquire(self, action_name: str) -> Optional[RunnerBase]:
        """Acquire a pre-loaded runner (removes from pool)."""
        return self._pool.pop(action_name, None)

    def size(self) -> int:
        return len(self._pool)

    def contains(self, action_name: str) -> bool:
        return action_name in self._pool
