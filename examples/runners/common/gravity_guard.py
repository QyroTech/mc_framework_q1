# -*- coding: utf-8 -*-
import csv
import math
import os

import numpy as np
from loguru import logger


class GravityGuard:
    """Mimic gravity reference guard aligned with mc's direction-cosine check."""

    def __init__(self, path="", threshold_deg=30.0, count_threshold=1, enabled=False):
        self.enabled = bool(enabled)
        self.path = path
        self.threshold_deg = float(threshold_deg)
        self.count_threshold = max(1, int(count_threshold))
        self.threshold_cos = math.cos(math.radians(max(0.0, min(self.threshold_deg, 180.0))))
        self.deviation_count = 0
        self.reference = np.zeros((0, 3), dtype=np.float32)
        if self.enabled:
            self.load(path)

    def load(self, path):
        if not path or not os.path.isfile(path):
            logger.warning(f"[GRAVITY_GUARD] reference csv missing, disabled: {path}")
            self.enabled = False
            return

        rows = []
        with open(path, "r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            for row in reader:
                rows.append([float(row["gx"]), float(row["gy"]), float(row["gz"])])

        if not rows:
            logger.warning(f"[GRAVITY_GUARD] empty reference csv, disabled: {path}")
            self.enabled = False
            return

        self.reference = np.array(rows, dtype=np.float32)
        logger.info(
            f"[GRAVITY_GUARD] loaded {os.path.basename(path)}: "
            f"frames={self.reference.shape[0]}, threshold={self.threshold_deg}deg, count={self.count_threshold}"
        )

    def reset(self):
        self.deviation_count = 0

    def reference_at(self, frame):
        if self.reference.size == 0:
            return None
        idx = max(0, min(int(frame), self.reference.shape[0] - 1))
        return self.reference[idx]

    def detect(self, current_gravity, frame):
        if not self.enabled:
            return False

        ref = self.reference_at(frame)
        if ref is None or not self._valid(current_gravity) or not self._valid(ref):
            return False

        cur = np.asarray(current_gravity, dtype=np.float32)
        ref = np.asarray(ref, dtype=np.float32)
        cos_angle = float(np.dot(cur / np.linalg.norm(cur), ref / np.linalg.norm(ref)))
        cos_angle = max(-1.0, min(1.0, cos_angle))
        if cos_angle < self.threshold_cos:
            self.deviation_count += 1
            if self.deviation_count >= self.count_threshold:
                angle = math.degrees(math.acos(cos_angle))
                logger.warning(
                    f"[GRAVITY_GUARD] deviation too large: frame={frame}, "
                    f"angle={angle:.2f}deg > {self.threshold_deg:.2f}deg"
                )
                return True
        else:
            self.deviation_count = 0
        return False

    @staticmethod
    def _valid(vec):
        arr = np.asarray(vec, dtype=np.float32)
        return np.all(np.isfinite(arr)) and float(np.dot(arr, arr)) > 1e-6
