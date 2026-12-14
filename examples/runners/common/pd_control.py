# -*- coding: utf-8 -*-
"""PD control and transition blending utilities for RL runners.

Consolidates PD effort computation and transition window blending logic
that was duplicated across multiple runner files.
"""
import numpy as np


def compute_pd_effort(target_pos, current_pos, current_vel, kp, kd):
    """Compute PD control effort for position tracking.

    Standard PD control law: effort = (target - current) * kp - vel * kd

    Args:
        target_pos: Target position (array or scalar)
        current_pos: Current position (array or scalar)
        current_vel: Current velocity (array or scalar)
        kp: Proportional gain (array or scalar)
        kd: Derivative gain (array or scalar)

    Returns:
        PD effort: (target_pos - current_pos) * kp - current_vel * kd
    """
    return (target_pos - current_pos) * kp - current_vel * kd


def transition_blend(pre_target_pos, policy_target_pos, elapsed_time, window_duration):
    """Linear blend from pre_target_pos to policy_target_pos over window_duration.

    Used to smoothly transition from the previous action's target position
    to the new policy's target position at the start of each action.

    Args:
        pre_target_pos: Starting position (at elapsed_time=0)
        policy_target_pos: Target position (at elapsed_time=window_duration)
        elapsed_time: Time elapsed since transition start (seconds)
        window_duration: Total transition window duration (seconds)

    Returns:
        Blended target position. Returns policy_target_pos if window_duration <= 0
        or if elapsed_time >= window_duration (transition complete).
    """
    if window_duration <= 0:
        return policy_target_pos

    alpha = min(float(elapsed_time) / window_duration, 1.0)
    return (1.0 - alpha) * pre_target_pos + alpha * policy_target_pos
