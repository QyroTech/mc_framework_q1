# -*- coding: utf-8 -*-
"""
Action sequence sequencer.
Maps to C++ src/use_cases/action_sequencer.cpp

Pure sequence advancement logic — no IO, no threading.
"""
import threading
from typing import Dict, Optional

from loguru import logger

from ..common.config_types import ActionSequence, SequenceMap


class ActionSequencer:
    """
    Manages named action sequences.
    start() → returns first action name.
    advance() → returns next action name (or end_action when complete).
    """

    def __init__(self, sequences: SequenceMap):
        self._sequences = sequences
        self._current_sequence: str = ""
        self._step: int = 0
        self._lock = threading.Lock()

    def start(self, seq_name: str) -> str:
        """Start a sequence. Returns the first action name, or empty if not found."""
        seq = self._sequences.get(seq_name)
        if seq is None:
            logger.error(f"ActionSequencer: sequence '{seq_name}' not found")
            return ""

        if not seq.actions:
            logger.warning(f"ActionSequencer: sequence '{seq_name}' has no steps")
            return ""

        with self._lock:
            self._current_sequence = seq_name
            self._step = 0
        logger.info(f"ActionSequencer: started sequence '{seq_name}'")
        return seq.actions[0].action

    def stop(self):
        """Stop the current sequence."""
        with self._lock:
            self._current_sequence = ""
            self._step = 0

    def peek_next_action(self) -> str:
        """
        Preview the next action without advancing the step counter.
        Returns empty string if sequence is inactive or at the end.
        """
        with self._lock:
            if not self._current_sequence:
                return ""
            seq = self._sequences[self._current_sequence]
            next_step = self._step + 1
            if next_step >= len(seq.actions):
                return seq.end_action
            return seq.actions[next_step].action

    def advance(self) -> str:
        """
        Advance to the next step.
        Returns the next action name. Empty string = sequence ended.
        """
        with self._lock:
            if not self._current_sequence:
                return ""

            seq = self._sequences[self._current_sequence]
            self._step += 1

            if self._step >= len(seq.actions):
                # Sequence complete, return end_action
                end = seq.end_action
                logger.info(f"ActionSequencer: sequence '{self._current_sequence}' "
                            f"completed → end_action={end}")
                self._current_sequence = ""
                self._step = 0
                return end

            return seq.actions[self._step].action

    def is_active(self) -> bool:
        with self._lock:
            return bool(self._current_sequence)

    def name(self) -> str:
        with self._lock:
            return self._current_sequence

    def current_step(self) -> int:
        with self._lock:
            return self._step

    def current_sequence(self) -> Optional[ActionSequence]:
        with self._lock:
            if not self._current_sequence:
                return None
            return self._sequences.get(self._current_sequence)

    def current_duration_sec(self) -> float:
        """Get the duration of the current step."""
        with self._lock:
            seq = self._sequences.get(self._current_sequence) if self._current_sequence else None
            if seq and self._step < len(seq.actions):
                return seq.actions[self._step].duration_sec
            return 0.0
