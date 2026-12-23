"""Wheel odometry for a differential-drive base, integrated client-side.

This is the arithmetic that used to run inside isfr_bridge (C++), moved out
as part of making the bridge pure transport — see DECISIONS.md. It is a
plain function of encoder angles and an optional heading: no bus, no
sockets, no clock. isfr.robot feeds it every sensor/joints sample it sees
and reads x, y, yaw off it; the tests drive it directly.

`update` takes *absolute* wheel angles, not deltas, and holds the previous
pair itself. Two properties follow:

- Feeding the same sample twice integrates nothing (the deltas are zero), so
  a repeat pose() read in one sync-mode tick is safe.
- A skipped sample loses the curvature of the arc between the two seen, never
  the distance travelled — free-running accuracy degrades with read rate
  rather than diverging.
"""

from __future__ import annotations

import math


class WheelOdometry:
    def __init__(self, wheel_radius: float, axle_length: float) -> None:
        self.wheel_radius = wheel_radius
        self.axle_length = axle_length
        self.x = 0.0
        self.y = 0.0
        # Dead-reckoned heading. When a heading is supplied to update() (the
        # world has an IMU) this is overwritten with it; otherwise it is the
        # running integral of the wheel-encoder difference.
        self.yaw = 0.0
        self._prev_left = 0.0
        self._prev_right = 0.0
        self._prev_heading = 0.0
        self._have_prev = False

    def update(
        self, left_angle: float, right_angle: float, heading: float | None = None
    ) -> None:
        """Fold one encoder sample in. left_angle/right_angle are cumulative
        wheel angles in radians; heading is the IMU yaw in radians, or None
        when the world has no IMU and yaw must be dead reckoned. The first
        call only establishes the baseline and moves nothing."""
        have_imu = heading is not None
        curr_heading = heading if have_imu else self.yaw
        if self._have_prev:
            d_left = (left_angle - self._prev_left) * self.wheel_radius
            d_right = (right_angle - self._prev_right) * self.wheel_radius
            if not have_imu:
                self.yaw += (d_right - d_left) / self.axle_length
                curr_heading = self.yaw
            # Project the arc along the midpoint of the previous and current
            # heading, not the previous one alone — halves systematic drift
            # on turns. atan2(sin, cos) reduces the difference to (-pi, pi]
            # so the midpoint stays right across the IMU yaw's +/-pi wrap.
            delta = math.atan2(
                math.sin(curr_heading - self._prev_heading),
                math.cos(curr_heading - self._prev_heading),
            )
            mid_heading = self._prev_heading + delta / 2.0
            ds = (d_left + d_right) / 2.0
            self.x += ds * math.cos(mid_heading)
            self.y += ds * math.sin(mid_heading)
        self._prev_left = left_angle
        self._prev_right = right_angle
        self._prev_heading = curr_heading
        self._have_prev = True
        if have_imu:
            self.yaw = heading
