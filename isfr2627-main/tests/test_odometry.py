"""Direct tests for isfr.odometry.WheelOdometry — no bus, no bridge. This
arithmetic ran in C++ until the thin-bridge change and had no test of its
own; these are it."""

import math

import pytest

from isfr.odometry import WheelOdometry

# TiagoBase.proto geometry, as isfr.robot passes it.
R = 0.0985
L = 0.404


def test_first_update_establishes_a_baseline_and_moves_nothing():
    odom = WheelOdometry(R, L)
    odom.update(5.0, 5.0, heading=0.3)
    assert odom.x == 0.0
    assert odom.y == 0.0


def test_straight_line_with_imu():
    odom = WheelOdometry(R, L)
    for angle in (0.0, 1.0, 2.0, 3.0):
        odom.update(angle, angle, heading=0.0)
    # Three equal 1-rad wheel steps along a fixed heading of 0.
    assert odom.x == pytest.approx(3.0 * R)
    assert odom.y == pytest.approx(0.0)
    assert odom.yaw == pytest.approx(0.0)


def test_spin_in_place_dead_reckoned():
    odom = WheelOdometry(R, L)
    # Wheels turn equal and opposite: no translation, pure rotation, and no
    # IMU so yaw must come from the encoder difference.
    for k in range(5):
        odom.update(-k * 0.5, k * 0.5, heading=None)
    assert odom.x == pytest.approx(0.0)
    assert odom.y == pytest.approx(0.0)
    # First call is the baseline; the next four each add
    # (d_right - d_left) / L = (0.5*R - (-0.5*R)) / L = R / L.
    assert odom.yaw == pytest.approx(4 * R / L)


def test_quarter_circle_arc_lands_where_geometry_says():
    odom = WheelOdometry(R, L)
    turn_radius = 1.0
    steps = 200
    # Start at the origin heading +x, turn left (CCW) about (0, turn_radius).
    # After 90 degrees the base is at (turn_radius, turn_radius), heading pi/2.
    left_dist = right_dist = 0.0
    for i in range(steps + 1):
        heading = (math.pi / 2) * i / steps
        odom.update(left_dist / R, right_dist / R, heading=heading)
        d_theta = (math.pi / 2) / steps
        left_dist += (turn_radius - L / 2) * d_theta
        right_dist += (turn_radius + L / 2) * d_theta
    assert odom.x == pytest.approx(turn_radius, abs=1e-3)
    assert odom.y == pytest.approx(turn_radius, abs=1e-3)
    assert odom.yaw == pytest.approx(math.pi / 2)


def test_repeating_a_sample_integrates_nothing():
    odom = WheelOdometry(R, L)
    odom.update(0.0, 0.0, heading=0.0)
    odom.update(2.0, 1.0, heading=0.2)
    x, y, yaw = odom.x, odom.y, odom.yaw
    odom.update(2.0, 1.0, heading=0.2)
    assert (odom.x, odom.y, odom.yaw) == (x, y, yaw)


def test_a_skipped_sample_keeps_the_distance():
    # Same total wheel travel, seen in one step vs two, along a fixed
    # heading: the straight-line distance must match regardless.
    every = WheelOdometry(R, L)
    for angle in (0.0, 1.0, 2.0):
        every.update(angle, angle, heading=0.0)
    skipped = WheelOdometry(R, L)
    skipped.update(0.0, 0.0, heading=0.0)
    skipped.update(2.0, 2.0, heading=0.0)
    assert skipped.x == pytest.approx(every.x)
