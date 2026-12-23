"""TIAGo's differential-drive geometry, as plain arithmetic.

isfr.robot converts a (linear, angular) command to wheel velocities with
these; the MuJoCo navigation backend does the same, so both clamp alike.
No imports beyond math: isfr.envs uses it and must stay free of zmq.
"""

from __future__ import annotations

# TiagoBase.proto geometry (R2025a), verified against the source: the wheel
# radius and the distance between the two wheel axes.
WHEEL_RADIUS = 0.0985
AXLE_LENGTH = 0.404
# maxVelocity of both wheel motors in the R2025a TiagoBase PROTO, rad/s.
WHEEL_MAX_VELOCITY = 10.1523
# `acceleration` of both wheel motors in the same PROTO, rad/s^2. Webots
# ramps a velocity command at this rate; isfr.robot relies on it doing so.
WHEEL_ACCELERATION = 5.0762


def wheel_velocities(
    linear: float, angular: float, max_velocity: float | None = WHEEL_MAX_VELOCITY
) -> tuple[float, float]:
    """(left, right) wheel angular velocities in rad/s, scaled down together
    if either exceeds `max_velocity`, so the arc's curvature is kept."""
    v_left = (linear - angular * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
    v_right = (linear + angular * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
    if max_velocity:
        scale = max(1.0, abs(v_left) / max_velocity, abs(v_right) / max_velocity)
        v_left /= scale
        v_right /= scale
    return v_left, v_right
