# -*- coding: utf-8 -*-
"""
Command cache interface.
Maps to C++ include/common/icmd_cache.h

Runner writes commands to cache, publish thread reads and sends to HAL.
"""
from abc import ABC, abstractmethod

from ..entities.types import CmdData


class ICmdCache(ABC):
    """Abstract command cache interface."""

    @abstractmethod
    def read(self) -> CmdData:
        """Read the latest command. Returns CmdData (count=0 if no new command)."""
        pass

    @abstractmethod
    def write(self, cmd: CmdData):
        """Write a new command to the cache."""
        pass
