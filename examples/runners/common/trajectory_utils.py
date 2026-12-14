# -*- coding: utf-8 -*-
"""Trajectory interpolation utilities for RL runners."""


def cubic_spline_pos(p0: float, v0: float, p1: float, v1: float, t: float, duration: float) -> float:
    """Cubic spline position interpolation between two waypoints.

    Computes smooth position trajectory with zero or specified boundary velocities.

    Args:
        p0: Start position
        v0: Start velocity
        p1: End position
        v1: End velocity
        t: Current time (clamped to [0, duration])
        duration: Total transition duration

    Returns:
        Interpolated position at time t. Returns p1 if duration <= 0.
    """
    if duration <= 0.0:
        return p1
    tau = max(0.0, min(t, duration))
    d2 = duration * duration
    d3 = d2 * duration
    a0 = p0
    a1 = v0
    a2 = (3.0 * (p1 - p0) / d2) - (2.0 * v0 + v1) / duration
    a3 = (-2.0 * (p1 - p0) / d3) + (v0 + v1) / d2
    return a0 + a1 * tau + a2 * tau * tau + a3 * tau * tau * tau
