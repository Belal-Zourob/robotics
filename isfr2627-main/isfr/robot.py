"""Client for isfr_bridge, the Webots controller that publishes TIAGo's
sensors and accepts motor commands over ZeroMQ. Never imports `controller` —
that is the point: this module works from any Python environment, on any
machine, with no Webots install and no WEBOTS_HOME. See DECISIONS.md for why
the robot is reached this way instead of student code wrapping the Webots
API directly.
"""

from __future__ import annotations

import functools
import math
import time

import numpy as np

from isfr.bus import Bus
from isfr.diffdrive import AXLE_LENGTH, WHEEL_RADIUS, wheel_velocities
from isfr.odometry import WheelOdometry

# drive() turns a (linear, angular) command into a pair of wheel velocities
# with TiagoBase's geometry, in isfr.diffdrive; the bridge no longer knows
# the robot is differential drive (see DECISIONS.md).
WHEEL_LEFT_MOTOR = "wheel_left_joint"
WHEEL_RIGHT_MOTOR = "wheel_right_joint"
WHEEL_LEFT_SENSOR = "wheel_left_joint_sensor"
WHEEL_RIGHT_SENSOR = "wheel_right_joint_sensor"

# TiagoRobotiqGripper.proto / Robotiq2f85Gripper.proto: the left finger is
# the only driven motor (the right is mechanically coupled), named
# "<name>::left finger joint", with a position sensor "<name> left finger
# joint sensor". Match on the substring so a world that renames the gripper
# still resolves, and so the ":: motor" and " sensor" spellings both hit.
GRIPPER_FINGER_SUBSTRING = "left finger joint"
GRIPPER_VELOCITY = 0.4

# Default wall-clock ceiling on a single sensor read. This is a liveness
# bound — a paused or dead simulator must not block a read forever — not a
# freshness setting. It is generous because a Webots basic time step can
# take far longer than its sim duration in wall-clock terms when the world
# runs below realtime (a furnished apartment at 0.1x realtime: ~320 ms per
# 32 ms step). At rates slower still, pass a larger timeout_ms explicitly.
_READ_TIMEOUT_MS = 1000


class BridgeError(RuntimeError):
    """isfr_bridge rejected a command, or did not answer at all."""


class Robot:
    # Every sensor topic the bridge may publish. Used to establish
    # subscriptions before switching to sync mode — see sync().
    _SENSOR_TOPICS = (
        "sensor/joints",
        "sensor/imu",
        "sensor/sonar",
        "sensor/scan",
        "sensor/camera",
        "sensor/depth",
    )
    # Topics the bridge samples on a sim-time schedule rather than every
    # step, so a sync-mode read cannot wait for the current tick on them.
    _IMAGE_TOPICS = ("sensor/camera", "sensor/depth")

    def __init__(
        self, pub_port: int = 5555, cmd_port: int = 5556, timeout_ms: int = 1000
    ) -> None:
        self._bus = Bus(pub_port=pub_port, cmd_port=cmd_port, timeout_ms=timeout_ms)
        # Subscribe to sensor/imu now, before any read, so the subscription
        # has propagated by the time _ingest_joints wants this tick's
        # heading — the first non-blocking read of a just-created SUB socket
        # returns nothing. Harmless in a world with no inertial unit.
        self._bus.ensure_subscribed("sensor/imu")
        self._sync_requested = False
        # The tick step() last synchronised us to. In sync mode a sensor read
        # must return a sample carrying at least this tick, not whatever the
        # PUB socket happens to deliver first.
        self._tick = 0
        # The newest sensor/joints tick this client has seen by any path.
        # wait_for_sample() blocks until a sample past it; _ingest_joints
        # keeps it current for every read.
        self._last_joints_tick = 0
        # The tick wait_for_sample() last returned, free-running. Once a loop
        # paces itself with it, reads return that tick's sample, as sync mode
        # returns step()'s, instead of each blocking for the next tick
        # (DECISIONS.md, 2026-10-08). None until then, so a loop that never
        # calls it keeps reads that wait for fresh data.
        self._heartbeat: int | None = None
        # describe() is world metadata — device inventory and per-motor
        # limits — so it is fetched once and cached. _call("describe")
        # bypasses this for a live round-trip.
        self._describe_cache: dict | None = None
        # Wheel odometry, integrated here from the encoder angles in every
        # sensor/joints sample this client sees (the bridge publishes raw
        # angles now, not a pose). Geometry is fixed; see the constants above.
        self._odometry = WheelOdometry(WHEEL_RADIUS, AXLE_LENGTH)

    def describe(self) -> dict:
        """Every device isfr_bridge found in the world: name, type, and for
        motors min_position / max_position / max_velocity. World metadata,
        fetched once and cached for the lifetime of this client."""
        if self._describe_cache is None:
            self._describe_cache = self._call("describe")
        return self._describe_cache

    def _motors(self) -> dict[str, dict]:
        return {
            d["name"]: d for d in self.describe()["devices"] if d.get("type") == "motor"
        }

    @functools.cached_property
    def _gripper_motor(self) -> str | None:
        """The gripper's driven finger motor, or None if the world has no
        gripper. Resolved from describe() by substring, then cached."""
        return next(
            (
                name
                for name in self._motors()
                if GRIPPER_FINGER_SUBSTRING in name and "sensor" not in name
            ),
            None,
        )

    def drive(self, linear: float, angular: float) -> None:
        """Drive the base: linear in m/s, angular in rad/s. Converted here to
        left/right wheel angular velocities via TiagoBase.proto's geometry
        and scaled down together if either exceeds the wheel motor's limit —
        the bridge just sets the two velocities it is given."""
        if not (math.isfinite(linear) and math.isfinite(angular)):
            raise BridgeError(
                f"invalid 'drive' command: linear and angular must be finite, "
                f"got linear={linear!r} angular={angular!r}"
            )
        motors = self._motors()
        limits = [
            motors[m]["max_velocity"]
            for m in (WHEEL_LEFT_MOTOR, WHEEL_RIGHT_MOTOR)
            if m in motors and motors[m].get("max_velocity", 0.0) > 0.0
        ]
        v_left, v_right = wheel_velocities(
            linear, angular, min(limits) if limits else None
        )
        self._send_velocity({WHEEL_LEFT_MOTOR: v_left, WHEEL_RIGHT_MOTOR: v_right})

    def _send_velocity(self, velocities: dict[str, float]) -> None:
        reply = self._call("joints/velocity", velocities=velocities)
        failed = {
            name: result
            for name, result in reply.get("results", {}).items()
            if result != "ok"
        }
        if failed:
            raise BridgeError(f"velocity command rejected: {failed}")

    def set_joints(self, positions: dict[str, float], strict: bool = True) -> dict:
        """Command named joints (arm_1_joint .. arm_7_joint, torso_lift_joint,
        head_1_joint, head_2_joint, ...) to target positions, in radians or
        metres per the device's own units. Wheel and gripper motors are
        rejected here since they are velocity-controlled — use drive() and
        gripper_open()/gripper_close().

        With strict=True (the default), any joint the bridge did not accept
        raises BridgeError naming the failures — a misspelled joint name is
        the single most likely mistake here, and a silently ignored command
        is a much worse failure mode than an exception. Pass strict=False to
        get the raw {name: "ok" or "error: ..."} result per joint instead."""
        motors = self._motors()
        velocity_motors = {WHEEL_LEFT_MOTOR, WHEEL_RIGHT_MOTOR}
        gripper = self._gripper_motor
        if gripper is not None:
            velocity_motors.add(gripper)
        to_send: dict[str, float] = {}
        results: dict[str, str] = {}
        for name, target in positions.items():
            if name in velocity_motors:
                results[name] = (
                    "error: velocity-controlled motor, use drive() or gripper_*()"
                )
                continue
            limits = motors.get(name)
            numeric = isinstance(target, (int, float)) and not isinstance(target, bool)
            if limits is not None and numeric:
                lo, hi = limits["min_position"], limits["max_position"]
                if lo < hi:  # Webots reports lo == hi == 0 for an unbounded joint
                    target = max(lo, min(hi, target))
            to_send[name] = target
        if to_send:
            reply = self._call("joints/position", positions=to_send)
            results.update(reply.get("results", {}))
        if strict:
            failed = {
                name: result for name, result in results.items() if result != "ok"
            }
            if failed:
                raise BridgeError(f"joint command rejected: {failed}")
        return results

    def _gripper_velocity(self, sign: float) -> None:
        motor = self._gripper_motor
        if motor is None:
            raise BridgeError("this world has no gripper motor")
        velocity = sign * GRIPPER_VELOCITY
        # Clamp against the motor's own limit, the way drive() does for the
        # wheels — describe() reports max_velocity per motor now, so lean on
        # that rather than on Webots silently clipping an over-fast setpoint.
        limit = self._motors().get(motor, {}).get("max_velocity", 0.0)
        if limit > 0.0:
            velocity = max(-limit, min(limit, velocity))
        self._send_velocity({motor: velocity})

    def gripper_open(self) -> None:
        self._gripper_velocity(-1.0)

    def gripper_close(self) -> None:
        self._gripper_velocity(1.0)

    def gripper_stop(self) -> None:
        """Halt the gripper finger where it is, rather than driving it to a
        physical stop. P1.2's grasp skill closes until gripper_position()
        stops changing, then stop()s — a fixed-velocity close against the
        stop gives no signal that anything was grasped.

        This commands velocity 0, which in Webots' velocity mode is a servo
        holding zero speed: it resists back-driving up to the motor's torque
        but applies no closing force. It is a grasp-*termination* primitive,
        not a grasp-*hold* one — an object may still slip during transport.
        If holding turns out to need force, the fix is to hold a small
        closing velocity instead of zero; the right value is empirical and
        belongs to P1.2 with a real object to grasp, not here."""
        self._gripper_velocity(0.0)

    def gripper_position(self, timeout_ms: int | None = _READ_TIMEOUT_MS) -> float:
        """The gripper finger joint's position from sensor/joints, in the
        joint's own units. Near the open limit with an empty gripper; held
        short of the closed limit when closed on an object."""
        positions = self.joints(timeout_ms)["positions"]
        for name, value in positions.items():
            if GRIPPER_FINGER_SUBSTRING in name:
                return value
        raise BridgeError(
            "no gripper finger position in sensor/joints — this world's "
            "gripper has no finger position sensor"
        )

    def gripper_limits(self) -> tuple[float, float]:
        """The finger joint's (open, closed) positions, from the motor
        limits describe() reports. gripper_close() drives the finger from
        the first toward the second and gripper_open() the other way — a
        hard assumption of isfr.robot's gripper verbs (gripper_close()
        commands a positive velocity, which raises the joint toward
        max_position), not something derived here. A grasp skill reads
        these to tell "reached the stop" from "stalled on an object"
        without hardcoding the range.

        Raises BridgeError in a world with no gripper, or if describe()
        gave the finger motor no position limits."""
        motor = self._gripper_motor
        if motor is None:
            raise BridgeError("this world has no gripper motor")
        limits = self._motors()[motor]
        try:
            return limits["min_position"], limits["max_position"]
        except KeyError as exc:
            raise BridgeError(
                f"describe() gave the gripper motor {motor!r} no {exc.args[0]}"
            ) from exc

    def sync(self, enabled: bool = True) -> None:
        """Switch isfr_bridge between free-running (the default) and
        synchronous stepping. In sync mode the simulator advances only on
        step(), so command sequences and their sensor effects are
        reproducible; a client that stops calling step() drops the bridge
        back to free-running after its own timeout rather than freezing
        Webots — step() detects this and raises, see its docstring.

        sync(True) first subscribes to every sensor topic and waits for one
        message on each: a subscription only receives what is published
        after it has propagated to the bridge, and sync mode publishes each
        topic exactly once per step(), so a subscription created after the
        switch would miss the step that should have filled it. Topics the
        world does not have simply never arrive and are skipped. This adds
        up to a few hundred ms to the call; it runs once."""
        if enabled:
            for topic in self._SENSOR_TOPICS:
                self._bus.ensure_subscribed(topic)
            for topic in self._SENSOR_TOPICS:
                # The socket has had time to join during the loop above, so
                # a topic the world publishes answers well inside this
                # timeout; an absent one just times out (returns None) and
                # is skipped.
                self._latest_prime(topic)
        reply = self._call("mode", sync=enabled)
        if reply.get("sync") != enabled:
            raise BridgeError(
                f"isfr_bridge did not switch to sync={enabled} (reported {reply.get('sync')!r})"
            )
        # Only now — a failed 'mode' command must not leave the client
        # believing sync was requested and then applying the sync-mode read
        # path against a free-running bridge.
        self._sync_requested = enabled

    def step(self) -> None:
        """Advance the simulator by one basic time step, waiting until the
        new sample is published before returning. Only meaningful after
        sync(True); a harmless no-op otherwise.

        After this returns, pose(), joints(), sonar() and scan() are pinned
        to the tick just stepped to: each returns that tick's sample
        (blocking briefly if the PUB socket has not delivered it yet), and
        repeat reads in the same tick return it again rather than raising.
        camera() and depth() refresh on a slower schedule, so they return
        the most recent frame as of this step.

        Raises BridgeError if sync(True) was requested but the bridge
        reports it has silently fallen back to free-running (a step timeout
        it only otherwise logs to its own stderr) — without this check, a
        client would believe it was still stepping deterministically while
        the simulator quietly free-ran underneath it."""
        reply = self._call("step")
        if self._sync_requested and not reply.get("sync", True):
            raise BridgeError(
                "isfr_bridge dropped out of sync mode (a step() timeout on its "
                "side) — results since are no longer reproducible; call sync(True) again"
            )
        self._tick = reply.get("tick", self._tick)
        if self._sync_requested:
            # Fold this step's sample into the odometry now — the bridge
            # published it before replying, so this does not block — so
            # pose() integrates exactly once per simulator step no matter
            # whether or how often the caller reads it. Refresh the IMU
            # first, so the encoder integration below uses this tick's
            # heading, not the previous one: that is what keeps sync-mode
            # odometry bit-identical to the old in-bridge integration.
            if self._publishes_imu():
                self._latest_raw("sensor/imu", _READ_TIMEOUT_MS)
            self._latest_raw("sensor/joints", _READ_TIMEOUT_MS)

    @property
    def tick(self) -> int:
        """The simulator tick step() last synchronised to. Monotonic;
        0 before the first step()."""
        return self._tick

    def time(self, timeout_ms: int | None = _READ_TIMEOUT_MS) -> float:
        """Current simulation time in seconds, from the newest published
        sample. This is the clock isfr.robot schedules against — never
        wall-clock time — so a run is timed the same whether the simulator
        is faster or slower than realtime."""
        return self._latest("sensor/joints", timeout_ms)["time"]

    def _clock(self) -> float:
        """time(), but a read that fails because nothing is being published
        (a dead bridge, or a world paused inside robot->step()) is reported
        as a stopped clock rather than as a bare topic timeout — the latter
        reads like a tuning problem, which this is not."""
        try:
            return self.time()
        except BridgeError as exc:
            raise BridgeError(
                "the simulation clock stopped — isfr_bridge is not running, "
                "or the world is paused"
            ) from exc

    def sleep(self, seconds: float) -> None:
        """Block until the simulation clock has advanced by `seconds`.
        Mode-agnostic: in sync mode it step()s until the clock passes the
        target, free-running it waits for fresh samples. Because it is sim
        time, a world running at 3x realtime returns in a third of the wall
        time and one at 0.3x takes three times as long — but a drive()
        started before the sleep covers the same distance either way, which
        wall-clock time.sleep() cannot promise.

        Raises BridgeError if the clock read fails outright (no bridge, or a
        world paused so hard it publishes nothing), and — the case that read
        still succeeds for — if the clock keeps reporting the same time for
        ~2s of wall time (a bridge publishing with a frozen clock). Either
        way the call surfaces the problem rather than hanging forever."""
        if not math.isfinite(seconds):
            raise BridgeError(
                f"invalid 'sleep' command: seconds must be finite, got {seconds!r}"
            )
        # The loop below needs reads that wait for fresh data; a paced loop
        # gets its heartbeat back at the tick the sleep ends on.
        paced = self._heartbeat is not None
        self._heartbeat = None
        last = self._clock()
        target = last + seconds
        stalled_at = time.monotonic()
        while last < target:
            if self._sync_requested:
                self.step()
            current = self._clock()
            if current > last:
                last, stalled_at = current, time.monotonic()
            elif time.monotonic() - stalled_at > 2.0:
                raise BridgeError(
                    "simulation clock has not advanced for 2s — isfr_bridge is "
                    "not running, or the world is paused"
                )
        if paced:
            self._heartbeat = self._last_joints_tick

    def wait_for_sample(self, timeout_ms: int | None = _READ_TIMEOUT_MS) -> dict:
        """Block until sensor/joints publishes a sample past the newest one
        this client has read, and return its header. In sync mode this
        steps the simulator — a fresh sample only appears on step() — and
        free-running it waits for the bridge's next publish. A skill's
        per-tick control loop calls this and never has to know the mode,
        the same way sleep() hides it for a fixed delay.

        This is the heartbeat, not a clock: it returns as soon as one tick
        has passed. Free-running, it also fixes the tick reads return: until
        the next call, pose(), time(), joints() and the other non-image reads
        give this tick's sample rather than wait for a newer one, as they do
        after step() in sync mode, so a loop can read one topic twice in a
        tick without losing the next. A skill that needs elapsed simulation time reads time()
        or calls sleep(). Raises BridgeError if nothing newer arrives within
        timeout_ms — a dead bridge, or a world paused so hard it publishes
        nothing — rather than hang."""
        if self._sync_requested:
            # step() publishes exactly one sample, at a tick past the last,
            # and raises if the bridge has fallen back to free-running.
            self.step()
            return self.joints(timeout_ms)
        target = self._last_joints_tick
        try:
            result = self._bus.latest_after("sensor/joints", target, timeout_ms)
        except Exception as exc:
            raise BridgeError(f"malformed 'sensor/joints' message: {exc}") from exc
        if result is None:
            raise BridgeError(
                "the simulation clock stopped — isfr_bridge is not running, "
                "or the world is paused"
            )
        self._ingest_joints(result[0])
        self._heartbeat = result[0].get("tick", 0)
        return result[0]

    def _has_inertial_unit(self) -> bool:
        """The world has an inertial unit, so pose() yaw is a measurement
        rather than dead reckoned from the wheel encoders."""
        return any(d.get("type") == "inertial_unit" for d in self.describe()["devices"])

    def _publishes_imu(self) -> bool:
        """The world has some inertial device — inertial unit, gyro or
        accelerometer — so isfr_bridge publishes sensor/imu at all. A gyro or
        accelerometer alone drives the topic (for angular_velocity /
        linear_acceleration) without making yaw a measurement."""
        inertial = {"inertial_unit", "gyro", "accelerometer"}
        return any(d.get("type") in inertial for d in self.describe()["devices"])

    def pose(self, timeout_ms: int | None = _READ_TIMEOUT_MS) -> dict:
        """Base pose: x and y integrated here from the wheel encoders in
        sensor/joints (see isfr.odometry), yaw from the IMU when the world
        has one and dead reckoned from the same encoders when it does not
        (check 'has_imu' in the result), plus roll/pitch and any raw
        gyro/accelerometer reading. Not ground truth — see PLAN.md P1.3c.

        Reading sensor/joints keeps the odometry current, so a control loop
        that calls pose() every step integrates at the full sample rate;
        one that reads rarely gets a coarser track between reads (in sync
        mode step() folds every tick in, so it stays exact there)."""
        has_imu = self._has_inertial_unit()
        # Read sensor/imu whenever the world publishes it — a gyro or
        # accelerometer alone drives the topic, and its angular_velocity /
        # linear_acceleration belong in the result even with no inertial unit
        # to make yaw a measurement. Read it first so _ingest_joints (below,
        # inside _latest) folds the encoder sample in against this step's
        # heading, not the last.
        imu = self._latest("sensor/imu", timeout_ms) if self._publishes_imu() else None
        joints = self._latest("sensor/joints", timeout_ms)
        odom = self._odometry
        result = {
            "time": joints["time"],
            "tick": joints.get("tick", 0),
            "x": odom.x,
            "y": odom.y,
            "yaw": odom.yaw,
            "roll": 0.0,
            "pitch": 0.0,
            "has_imu": has_imu,
        }
        if imu is not None:
            result["roll"] = imu.get("roll", 0.0)
            result["pitch"] = imu.get("pitch", 0.0)
            for extra in ("angular_velocity", "linear_acceleration"):
                if extra in imu:
                    result[extra] = imu[extra]
        cv = joints.get("commanded_velocity", {})
        v_left = cv.get(WHEEL_LEFT_MOTOR, 0.0)
        v_right = cv.get(WHEEL_RIGHT_MOTOR, 0.0)
        result["commanded_linear_velocity"] = (v_left + v_right) / 2.0 * WHEEL_RADIUS
        result["commanded_angular_velocity"] = (
            (v_right - v_left) * WHEEL_RADIUS / AXLE_LENGTH
        )
        return result

    def joints(self, timeout_ms: int | None = _READ_TIMEOUT_MS) -> dict:
        """Latest {"positions": {...}, "commanded_velocity": {...}}:
        positions for every position sensor isfr_bridge found;
        commanded_velocity only for the velocity-controlled motors (the two
        wheels and the gripper finger), since for a position-controlled
        joint the motor's "velocity" is just its constant max-velocity
        setpoint, not a command."""
        return self._latest("sensor/joints", timeout_ms)

    def sonar(self, timeout_ms: int | None = _READ_TIMEOUT_MS) -> dict:
        """Latest {"time": ..., "values": {sensor_name: value}} for every
        base sonar, in each sensor's own native units (its Webots
        lookupTable, not metres)."""
        return self._latest("sensor/sonar", timeout_ms)

    def scan(self, timeout_ms: int | None = _READ_TIMEOUT_MS) -> dict:
        """Latest lidar reading: ranges plus angle_min/max/increment and
        range_min/max, metres and radians. ranges[i] lies at angle_min +
        i * angle_increment, counter-clockwise positive, and angle_min is
        the robot's right (-120 degrees on TIAGo's Hokuyo)."""
        return self._latest("sensor/scan", timeout_ms)

    def camera(self, timeout_ms: int | None = _READ_TIMEOUT_MS) -> np.ndarray:
        """The head camera's latest frame as a writable (height, width, 4)
        uint8 BGRA array."""
        header, data = self._latest_with_data("sensor/camera", timeout_ms)
        expected = header["height"] * header["width"] * 4
        if len(data) != expected:
            raise BridgeError(
                f"camera frame is {len(data)} bytes, header implies {expected}"
            )
        return (
            np.frombuffer(data, dtype=np.uint8)
            .reshape(header["height"], header["width"], 4)
            .copy()
        )

    def depth(self, timeout_ms: int | None = _READ_TIMEOUT_MS) -> np.ndarray:
        """The head depth sensor's latest frame as a writable (height,
        width) float32 array, metres."""
        return self.depth_stamped(timeout_ms)[1]

    def depth_stamped(
        self, timeout_ms: int | None = _READ_TIMEOUT_MS
    ) -> tuple[float, np.ndarray]:
        """The latest depth frame, as depth() gives it, and the simulation
        time it was taken. Images are published every 100 ms of simulation
        time, so the newest frame can be several ticks older than the newest
        joint sample; a moving robot must place it at the pose of its time."""
        header, data = self._latest_with_data("sensor/depth", timeout_ms)
        expected = header["height"] * header["width"] * 4  # float32
        if len(data) != expected:
            raise BridgeError(
                f"depth frame is {len(data)} bytes, header implies {expected}"
            )
        frame = (
            np.frombuffer(data, dtype=np.float32)
            .reshape(header["height"], header["width"])
            .copy()
        )
        return header["time"], frame

    def close(self) -> None:
        self._bus.close()

    def __enter__(self) -> "Robot":
        return self

    def __exit__(self, *exc_info) -> None:
        self.close()

    def _call(self, op: str, **fields) -> dict:
        try:
            reply = self._bus.call(op, **fields)
        except ValueError as exc:
            # Local serialisation failure (a non-finite field) — the bridge
            # was never contacted, so "unreachable" would be misleading.
            raise BridgeError(f"invalid '{op}' command: {exc}") from exc
        except Exception as exc:
            raise BridgeError(f"isfr_bridge unreachable: {exc}") from exc
        if not reply.get("ok", False):
            raise BridgeError(reply.get("error", f"'{op}' failed"))
        return reply

    def _latest(self, topic: str, timeout_ms: int | None) -> dict:
        header, _data = self._latest_raw(topic, timeout_ms)
        return header

    def _latest_with_data(
        self, topic: str, timeout_ms: int | None
    ) -> tuple[dict, bytes]:
        header, data = self._latest_raw(topic, timeout_ms)
        if data is None:
            raise BridgeError(f"'{topic}' message carried no image data")
        return header, data

    def _latest_raw(
        self, topic: str, timeout_ms: int | None
    ) -> tuple[dict, bytes | None]:
        if self._sync_requested:
            header, data = self._latest_synced(topic, timeout_ms)
        elif self._heartbeat is not None:
            header, data = self._latest_paced(topic, timeout_ms)
        else:
            try:
                result = self._bus.latest(topic, timeout_ms)
            except Exception as exc:
                # A malformed or truncated message (bad JSON, wrong frame
                # count) is a transport-layer problem, same trust boundary
                # as a rejected command — it should raise the same exception
                # type, not leak json.JSONDecodeError/ValueError/IndexError.
                raise BridgeError(f"malformed '{topic}' message: {exc}") from exc
            if result is None:
                raise BridgeError(
                    f"no '{topic}' message received within {timeout_ms}ms"
                )
            header, data = result
        if topic == "sensor/joints":
            # Every joints sample the client sees, by any path, feeds the
            # odometry — see pose(). One hook here rather than an updater
            # call from each of pose()/joints(), so that reading joints
            # never looks like it has a side effect the reader did not ask
            # for while still keeping the estimate current.
            self._ingest_joints(header)
        return header, data

    def _ingest_joints(self, header: dict) -> None:
        # Every joints sample the client sees funnels through here, so this
        # is also where the newest tick is recorded — wait_for_sample()
        # waits for one past it. Done before the wheel-encoder check below so
        # a world with no wheels still advances it.
        self._last_joints_tick = max(self._last_joints_tick, header.get("tick", 0))
        positions = header.get("positions", {})
        left = positions.get(WHEEL_LEFT_SENSOR)
        right = positions.get(WHEEL_RIGHT_SENSOR)
        if left is None or right is None:
            return  # no wheel encoders in this world; pose() x/y stay at 0
        heading = None
        if self._has_inertial_unit():
            if not self._sync_requested:
                # joints(), time() and sleep() all reach here without ever
                # reading sensor/imu, so the cached heading below can be
                # many ticks stale (a drive-and-sleep loop that never calls
                # pose() is exactly that case). Refresh it non-blockingly
                # first. In sync mode step() already pulled this tick's IMU
                # sample, and a read here would disturb the barrier's cache.
                try:
                    self._bus.latest("sensor/imu", 0)
                except Exception as exc:
                    raise BridgeError(f"malformed 'sensor/imu' message: {exc}") from exc
            imu = self._bus.cached("sensor/imu")
            heading = imu[0].get("yaw") if imu is not None else None
            if heading is None:
                # The world has an IMU but this tick's heading has not
                # arrived. Skip the sample rather than dead reckon a yaw
                # that pose() would then contradict by reporting
                # has_imu: True. WheelOdometry holds its own previous
                # encoder pair, so the cost is one arc's curvature, not the
                # distance travelled. Only a world with no IMU at all feeds
                # update() a None heading.
                return
        self._odometry.update(left, right, heading)

    def _latest_prime(self, topic: str) -> None:
        # Read one message to prime a subscription and its cache before sync
        # mode. A timeout just means the world has no such device; a
        # malformed frame is a real transport fault and should surface.
        try:
            self._bus.latest(topic, 300)
        except Exception as exc:
            raise BridgeError(f"malformed '{topic}' message: {exc}") from exc

    def _latest_synced(
        self, topic: str, timeout_ms: int | None
    ) -> tuple[dict, bytes | None]:
        if topic in self._IMAGE_TOPICS:
            return self._latest_synced_image(topic, timeout_ms)
        # Odometry, joints, sonar and scan are published once per step() at
        # that step's tick. If the cache already carries the tick we stepped
        # to, return it (a second pose() in one control step must not block
        # for a message that will never come); otherwise wait, under the
        # caller's deadline, for a sample at least that new.
        cached = self._bus.cached(topic)
        if cached is not None and cached[0].get("tick", -1) >= self._tick:
            return cached
        deadline = (
            None if timeout_ms is None else time.monotonic() + timeout_ms / 1000.0
        )
        while True:
            if deadline is None:
                remaining: int | None = None
            else:
                remaining = max(0, int((deadline - time.monotonic()) * 1000))
            try:
                result = self._bus.latest(topic, remaining)
            except Exception as exc:
                raise BridgeError(f"malformed '{topic}' message: {exc}") from exc
            if result is not None and result[0].get("tick", -1) >= self._tick:
                return result
            if deadline is not None and time.monotonic() >= deadline:
                raise BridgeError(
                    f"no '{topic}' message at tick >= {self._tick} within {timeout_ms}ms"
                )

    def _latest_paced(
        self, topic: str, timeout_ms: int | None
    ) -> tuple[dict, bytes | None]:
        # Free-running, after wait_for_sample(): the sync-mode rule with the
        # heartbeat in place of step()'s tick. Images take whatever is newest,
        # as they do in sync mode.
        if topic in self._IMAGE_TOPICS:
            return self._latest_synced_image(topic, timeout_ms)
        cached = self._bus.cached(topic)
        if cached is not None and cached[0].get("tick", -1) >= self._heartbeat:
            return cached
        try:
            result = self._bus.latest_after(topic, self._heartbeat - 1, timeout_ms)
        except Exception as exc:
            raise BridgeError(f"malformed '{topic}' message: {exc}") from exc
        if result is None:
            raise BridgeError(
                f"no '{topic}' message at tick >= {self._heartbeat} within {timeout_ms}ms"
            )
        return result

    def _latest_synced_image(
        self, topic: str, timeout_ms: int | None
    ) -> tuple[dict, bytes | None]:
        # Camera and depth refresh on a sim-time schedule (IMAGE_SAMPLING_MS),
        # not every step, so there is no frame stamped with the current tick
        # to wait for. In sync mode the bridge never publishes ahead of the
        # step we are on, so "newest available" is the last frame published,
        # which can be several ticks old; depth_stamped() gives its time.
        # Take whatever is queued, else the last frame seen, else — only on a
        # first read with nothing yet — block briefly.
        try:
            result = self._bus.latest(topic, 0)
        except Exception as exc:
            raise BridgeError(f"malformed '{topic}' message: {exc}") from exc
        if result is not None:
            return result
        cached = self._bus.cached(topic)
        if cached is not None:
            return cached
        try:
            result = self._bus.latest(topic, timeout_ms)
        except Exception as exc:
            raise BridgeError(f"malformed '{topic}' message: {exc}") from exc
        if result is None:
            raise BridgeError(f"no '{topic}' message received within {timeout_ms}ms")
        return result
