"""A pure-Python stand-in for isfr_bridge, speaking the same PUB/REP wire
protocol (see webots/controllers/isfr_bridge/isfr_bridge.cpp) against a
synthetic device set, so isfr.robot is testable with no Webots running.
Binds to OS-assigned ports rather than the bridge's usual 5555/5556, so
tests never collide with a real bridge or with each other.

Keeping this faithful to the real bridge's behaviour (not just its op
names) matters: a test that passes against a fake with different semantics
validates nothing about the actual protocol. Like the real bridge, this one
sets the per-motor position/velocity setpoints it is told to with no
kinematics or name policy of its own (isfr.robot owns those now), reports
commanded_velocity only for motors actually velocity-commanded, and
acknowledges a step only after ticking — see _run. sensor/imu carries a yaw
integrated from the wheel encoders: the real inertial unit measures it, but
the fake has no physics, so this stands in for it — enough for a test to
tell a current heading from a stale one.

This module is course infrastructure, not a private test helper: exercise
Self Checks and student project code import it. Two consequences.

**The supported surface.** These knobs stage a world and are safe to build a
Self Check on:

    has_gripper           world has a gripper at all
    has_imu               world has an inertial unit
    has_gyro              world has a gyro but no inertial unit
    grasp_obstruction     an object between the jaws, so a grasp can succeed
    release_obstruction   something fouling the jaws, so a release can fail
    freeze_time           publish but stop the sim clock, for stall guards

Each is documented where it is defined. Everything else is internal and may
change without notice — in particular truncate_images, emit_headerless_message,
image_every and lidar_resolution, which bend the wire format deliberately so
isfr.bus can be tested against malformed input and against socket queues
that fill up. Nothing outside this repository should
depend on them.

`headless_robot()` is the entry point most callers want: a bridge and a
connected robot, past the slow-joiner window, staged with those knobs. It
serves the Self Checks that need no simulator — not all of them, since some
(week 1's odometry loop) need real Webots.

**The drift obligation.** This file reimplements isfr_bridge.cpp's wire
protocol. When that protocol changes, this must change with it, in the same
commit. A fake that has drifted does not fail loudly; it silently validates
nothing, and now it would do so for student code as well as for this suite.
"""

from __future__ import annotations

import json
import threading
import time
from contextlib import contextmanager

import numpy as np
import zmq

from isfr.knowledge.topology import Hint, compose
from isfr.robot import AXLE_LENGTH, WHEEL_RADIUS, Robot
from isfr.skills.base import Skill, Termination

IMAGE_WIDTH = 4
IMAGE_HEIGHT = 3

# Wheel encoder sensor names — isfr.robot integrates x/y/yaw off these.
WHEEL_LEFT_SENSOR = "wheel_left_joint_sensor"
WHEEL_RIGHT_SENSOR = "wheel_right_joint_sensor"

GRIPPER_MOTOR_NAME = "front::left finger joint"
# The finger's position sensor, as Robotiq2f85Gripper.proto names it
# ("<name> left finger joint sensor"). Published in sensor/joints.positions;
# isfr.robot.gripper_position() finds it by the "left finger joint" substring.
GRIPPER_SENSOR_NAME = "front left finger joint sensor"
# The finger joint's range and speed, measured against real Webots (P1.2
# task A, webots/worlds/isfr_devices.wbt): open sits at ~0.0, closing on
# nothing drives the finger to its max_position stop at ~0.8 and stalls
# there, and the motor's own max_velocity is 2.0 rad/s. isfr.robot commands
# 0.4 rad/s, so a full close takes ~2 s. The earlier 0.045 was ~18x too
# small — a grasp-termination test tuned against it meant nothing.
GRIPPER_OPEN_POSITION = 0.0
GRIPPER_CLOSED_POSITION = 0.8
GRIPPER_MAX_VELOCITY = 2.0
# The seven arm joints with the Webots R2025a limits from the Tiago PROTOs,
# so a whole-arm command such as isfr.envs' tuck is accepted and clamped as
# the real bridge would. The torso and head are not bounded here.
JOINT_LIMITS = {
    "arm_1_joint": (0.07, 2.68),
    "arm_2_joint": (-1.5, 1.02),
    "arm_3_joint": (-3.46, 1.5),
    "arm_4_joint": (-0.32, 2.29),
    "arm_5_joint": (-2.07, 2.07),
    "arm_6_joint": (-1.39, 1.39),
    "arm_7_joint": (-2.07, 2.07),
}
ARM_MOTORS = tuple(JOINT_LIMITS)
# What every motor except the finger reports in describe(); a real world
# reads it per device.
MOTOR_MAX_VELOCITY = 10.15
# Milliseconds per tick, reported by describe() as basic_time_step. Matches
# the 0.032 s _tick advance below.
BASIC_TIME_STEP_MS = 32

LIDAR_NAME = "Hokuyo URG-04LX-UG01"
# Deliberately few rays — a synthetic scan for exercising the wire format,
# not a faithful Hokuyo replica. The field of view is the real device's 240
# degrees, since isfr.envs.base.resample_scan rejects a narrower scan.
LIDAR_RESOLUTION = 8
LIDAR_FOV = 4.18879

# Matches isfr_bridge.cpp's SYNC_TIMEOUT_MS. A short value here would make
# the fallback-to-free-running race against a test's own sleeps between
# step() calls — the real bridge avoids the same race by giving a client
# generous headroom, so the fake one should too.
SYNC_TIMEOUT_MS = 2000


class FakeBridge:
    def __init__(self) -> None:
        self._ctx = zmq.Context.instance()

        self._pub = self._ctx.socket(zmq.PUB)
        # isfr_bridge.cpp's value. It bounds how many unread messages a
        # subscriber can have in flight before PUB starts dropping new ones,
        # which is what a test of isfr.bus's queue behaviour depends on.
        self._pub.setsockopt(zmq.SNDHWM, 20)
        self.pub_port = self._pub.bind_to_random_port("tcp://127.0.0.1")

        self._rep = self._ctx.socket(zmq.REP)
        self.cmd_port = self._rep.bind_to_random_port("tcp://127.0.0.1")

        self._lock = threading.Lock()
        self._positions = {
            **dict.fromkeys(ARM_MOTORS, 0.0),
            "torso_lift_joint": 0.0,
            "head_1_joint": 0.0,
            "head_2_joint": 0.0,
            GRIPPER_SENSOR_NAME: 0.0,
            # Wheel encoders — isfr.robot integrates x/y/yaw off these now.
            WHEEL_LEFT_SENSOR: 0.0,
            WHEEL_RIGHT_SENSOR: 0.0,
        }
        # The motors that can take a velocity command. Their setpoint shows
        # up in sensor/joints.commanded_velocity only once actually
        # commanded — _velocity_mode tracks that, mirroring the real bridge.
        self._commanded_velocity = {
            "wheel_left_joint": 0.0,
            "wheel_right_joint": 0.0,
            GRIPPER_MOTOR_NAME: 0.0,
        }
        self._velocity_mode: set[str] = set()
        self._yaw = self._time = 0.0
        self._sync = False
        self.tick_count = 0

        # Test knobs for the client's error paths — off by default.
        self.truncate_images = False
        self.emit_headerless_message = False
        # Camera/depth refresh every N ticks, like the real bridge's
        # sim-time IMAGE_SAMPLING_MS throttle. 1 = every tick.
        self.image_every = 1
        # Rays per sensor/scan message. The default keeps messages tiny; a
        # test raises it to real-lidar message sizes (the Hokuyo's 667 rays
        # are ~12 KB of JSON), where an unread topic fills the socket queues
        # within tens of steps.
        self.lidar_resolution = LIDAR_RESOLUTION
        # Keep publishing but stop advancing the sim clock — stands in for a
        # paused world, to exercise Robot.sleep()'s stall guard.
        self.freeze_time = False
        # Whether this world has an inertial unit: listed in describe() and
        # putting roll/pitch/yaw in sensor/imu when True, absent when False
        # (Robot.pose() then dead reckons yaw from the wheel encoders).
        self.has_imu = True
        # Whether this world has a gyro but no inertial unit: sensor/imu is
        # still published (carrying angular_velocity, no yaw), so Robot.pose()
        # surfaces the gyro reading while reporting has_imu False.
        self.has_gyro = False
        # Whether this world has a gripper: its finger motor in describe() and
        # its finger position sensor in sensor/joints when True, both absent
        # when False (Robot's gripper verbs then raise).
        self.has_gripper = True
        # An object between the jaws: the closing finger stalls here instead
        # of running to its stop, so the grasp skill's success termination
        # is reachable with no Webots. None = empty gripper. Only bites while
        # closing; opening is unaffected.
        self.grasp_obstruction: float | None = None
        # The opening mirror of grasp_obstruction: the finger stalls here
        # instead of reaching the open limit, so the release skill's two
        # failure terminations are reachable with no Webots. None = opens
        # freely. Only bites while opening; closing is unaffected.
        self.release_obstruction: float | None = None

        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2)
        self._pub.close(0)
        self._rep.close(0)

    def __enter__(self) -> "FakeBridge":
        return self

    def __exit__(self, *exc_info) -> None:
        self.stop()

    # -- server loop, mirrors isfr_bridge.cpp's structure ---------------
    #
    # As in the real bridge, a "step" reply is sent only after _tick() has
    # actually run, not before — otherwise a client's very next read can
    # race and see the pre-step sample.

    def _run(self) -> None:
        while not self._stop.is_set():
            if self._sync:
                got_step = False
                while not got_step and self._sync and not self._stop.is_set():
                    if not self._poll_for_command(SYNC_TIMEOUT_MS):
                        if self._stop.is_set():
                            break
                        self._sync = False
                        break
                    raw = self._recv()
                    if raw is None:
                        continue
                    reply, is_step = self._handle_raw(raw)
                    if is_step:
                        self._tick()
                        reply["tick"] = self.tick_count
                        got_step = True
                    self._rep.send_json(reply)
            else:
                while self._rep.poll(0, zmq.POLLIN):
                    raw = self._recv()
                    if raw is None:
                        break
                    reply, is_step = self._handle_raw(raw)
                    if is_step:
                        reply["tick"] = self.tick_count
                    self._rep.send_json(reply)
                self._tick()
                time.sleep(0.01)

    def _poll_for_command(self, timeout_ms: int) -> bool:
        # Poll in short slices so stop() is noticed promptly rather than
        # after a full SYNC_TIMEOUT_MS block — otherwise the thread can still
        # be in poll() when stop() closes the socket under it.
        waited = 0
        while waited < timeout_ms and not self._stop.is_set():
            if self._rep.poll(min(100, timeout_ms - waited), zmq.POLLIN):
                return True
            waited += 100
        return False

    def _recv(self) -> bytes | None:
        try:
            return self._rep.recv(flags=zmq.NOBLOCK)
        except zmq.error.Again:
            return None

    def _handle_raw(self, raw: bytes) -> tuple[dict, bool]:
        # Mirrors isfr_bridge.cpp's serve_one: a malformed frame is reported
        # as such (not as an unknown op), and a well-formed command whose
        # fields are the wrong type gets an error reply rather than taking
        # the server thread down.
        try:
            msg = json.loads(raw)
        except ValueError as exc:
            return {"ok": False, "error": f"malformed JSON: {exc}"}, False
        if not isinstance(msg, dict):
            return {"ok": False, "error": "command must be a JSON object"}, False
        try:
            return self._dispatch(msg)
        except Exception as exc:  # noqa: BLE001 - deliberately broad, matches the C++ catch(...)
            return {"ok": False, "error": f"bad command: {exc}"}, False

    def _known_names(self) -> set[str]:
        # Every motor and position sensor this world exposes. Mirrors the
        # real bridge: with no gripper the finger motor and its sensor simply
        # do not exist, so a command naming either gets "unknown motor".
        names = {*self._positions, *self._commanded_velocity}
        if not self.has_gripper:
            names -= {GRIPPER_MOTOR_NAME, GRIPPER_SENSOR_NAME}
        return names

    def _published_positions(self) -> dict:
        positions = dict(self._positions)
        if not self.has_gripper:
            positions.pop(GRIPPER_SENSOR_NAME, None)
        return positions

    def _dispatch(self, msg: dict) -> tuple[dict, bool]:
        op = msg.get("op", "")
        with self._lock:
            if op == "describe":
                # Position-controlled motors, then the velocity-controlled
                # ones. GRIPPER_SENSOR_NAME is a position sensor, not a
                # motor, so it is not listed here (it only appears in
                # sensor/joints.positions).
                names = [
                    *ARM_MOTORS,
                    "torso_lift_joint",
                    *(
                        n
                        for n in self._commanded_velocity
                        if self.has_gripper or n != GRIPPER_MOTOR_NAME
                    ),
                ]
                devices = []
                for n in names:
                    lo, hi = JOINT_LIMITS.get(n, (0.0, 0.0))
                    max_velocity = MOTOR_MAX_VELOCITY
                    if n == GRIPPER_MOTOR_NAME:
                        # The finger is a bounded joint with its own speed
                        # limit (the wheels are unbounded, lo == hi == 0);
                        # describe() is where a grasp skill reads that range.
                        lo, hi = GRIPPER_OPEN_POSITION, GRIPPER_CLOSED_POSITION
                        max_velocity = GRIPPER_MAX_VELOCITY
                    devices.append(
                        {
                            "name": n,
                            "type": "motor",
                            "min_position": lo,
                            "max_position": hi,
                            "max_velocity": max_velocity,
                        }
                    )
                if self.has_imu:
                    devices.append({"name": "inertial unit", "type": "inertial_unit"})
                if self.has_gyro:
                    devices.append({"name": "gyro", "type": "gyro"})
                return {
                    "ok": True,
                    "devices": devices,
                    "basic_time_step": BASIC_TIME_STEP_MS,
                }, False
            if op == "joints/position":
                results = {}
                known = self._known_names()
                for name, value in msg.get("positions", {}).items():
                    if name not in known:
                        results[name] = "error: unknown motor"
                        continue
                    target = float(value)
                    lo, hi = JOINT_LIMITS.get(name, (None, None))
                    if lo is not None:
                        target = max(lo, min(hi, target))
                    self._positions[name] = target
                    self._velocity_mode.discard(name)
                    results[name] = "ok"
                return {"ok": True, "results": results}, False
            if op == "joints/velocity":
                results = {}
                known = self._known_names()
                for name, value in msg.get("velocities", {}).items():
                    if name not in known:
                        results[name] = "error: unknown motor"
                        continue
                    self._commanded_velocity[name] = float(value)
                    self._velocity_mode.add(name)
                    results[name] = "ok"
                return {"ok": True, "results": results}, False
            if op == "mode":
                self._sync = bool(msg.get("sync", self._sync))
                return {"ok": True, "sync": self._sync}, False
            if op == "step":
                return {"ok": True, "sync": self._sync}, True
            return {"ok": False, "error": f"unknown op: {op}"}, False

    def _tick(self) -> None:
        with self._lock:
            dt = BASIC_TIME_STEP_MS / 1000
            if not self.freeze_time:
                self._time += dt
            self.tick_count += 1
            # Advance the wheel encoders under their commanded velocity, so
            # drive() -> joints/velocity -> encoders -> isfr.robot odometry
            # is a real loop rather than a canned pose.
            d_left = self._commanded_velocity["wheel_left_joint"] * dt
            d_right = self._commanded_velocity["wheel_right_joint"] * dt
            self._positions[WHEEL_LEFT_SENSOR] += d_left
            self._positions[WHEEL_RIGHT_SENSOR] += d_right
            # Stand-in for the inertial unit: integrate yaw from the same
            # wheel deltas, with isfr.robot's geometry so the two never drift
            # apart. A test that drives and sleeps without reading pose()
            # relies on this yaw moving to catch a frozen heading.
            self._yaw += (d_right - d_left) * WHEEL_RADIUS / AXLE_LENGTH
            # Move the finger toward its stop under whatever velocity was
            # last commanded, so gripper_position() shows a response and
            # gripper_stop() visibly freezes it.
            gv = self._commanded_velocity.get(GRIPPER_MOTOR_NAME, 0.0)
            ceiling = GRIPPER_CLOSED_POSITION
            floor = GRIPPER_OPEN_POSITION
            if gv > 0.0 and self.grasp_obstruction is not None:
                ceiling = min(ceiling, self.grasp_obstruction)
            if gv < 0.0 and self.release_obstruction is not None:
                floor = max(floor, self.release_obstruction)
            self._positions[GRIPPER_SENSOR_NAME] = min(
                ceiling,
                max(
                    floor,
                    self._positions[GRIPPER_SENSOR_NAME] + gv * dt,
                ),
            )
            # As isfr_bridge.cpp's advance() does: without it, stepping this
            # fast lets PUB's stale view of a subscriber's queue drop
            # messages the subscriber is reading promptly.
            self._pub.getsockopt(zmq.EVENTS)
            self._publish(
                "sensor/joints",
                {
                    "time": self._time,
                    "positions": self._published_positions(),
                    "commanded_velocity": {
                        n: self._commanded_velocity[n] for n in self._velocity_mode
                    },
                },
            )
            if self.has_imu or self.has_gyro:
                # No has_imu field: describe() is the one source for whether
                # this world has an inertial unit (see isfr_bridge.cpp).
                imu = {"time": self._time}
                if self.has_imu:
                    imu.update(roll=0.0, pitch=0.0, yaw=self._yaw)
                if self.has_gyro:
                    imu["angular_velocity"] = [0.0, 0.0, 0.0]
                self._publish("sensor/imu", imu)
            self._publish(
                "sensor/sonar",
                {"time": self._time, "values": {"base_sonar_01_link": 1.0}},
            )
            self._publish(
                "sensor/scan",
                {
                    "time": self._time,
                    "name": LIDAR_NAME,
                    "ranges": [3.0] * self.lidar_resolution,
                    "angle_min": -LIDAR_FOV / 2,
                    "angle_max": LIDAR_FOV / 2,
                    "angle_increment": LIDAR_FOV / (self.lidar_resolution - 1),
                    "range_min": 0.02,
                    "range_max": 5.6,
                },
            )
            if self.tick_count % self.image_every != 0:
                return
            image = np.zeros((IMAGE_HEIGHT, IMAGE_WIDTH, 4), dtype=np.uint8)
            self._publish(
                "sensor/camera",
                {
                    "time": self._time,
                    "name": "Astra rgb",
                    "width": IMAGE_WIDTH,
                    "height": IMAGE_HEIGHT,
                    "encoding": "bgra8",
                },
                image.tobytes(),
            )
            depth = np.full((IMAGE_HEIGHT, IMAGE_WIDTH), 2.5, dtype=np.float32)
            self._publish(
                "sensor/depth",
                {
                    "time": self._time,
                    "name": "Astra depth",
                    "width": IMAGE_WIDTH,
                    "height": IMAGE_HEIGHT,
                    "encoding": "float32",
                    "min_range": 0.6,
                    "max_range": 8.0,
                },
                depth.tobytes(),
            )

    def _publish(self, topic: str, header: dict, data: bytes | None = None) -> None:
        if self.emit_headerless_message:
            self._pub.send(topic.encode() + b"\0")
            return
        # tick is stamped into every header, as isfr_bridge.cpp does, so a
        # sync-mode client can wait for the sample belonging to the step it
        # just took.
        header = {**header, "tick": self.tick_count}
        parts = [topic.encode(), json.dumps(header).encode()]
        if data is not None:
            parts.append(data[:-1] if self.truncate_images else data)
        # One NUL-separated frame, as isfr_bridge.cpp's publish() sends.
        self._pub.send(b"\0".join(parts))


# How long to wait for the SUB socket's subscription to reach the publisher.
# Generous because it guards a loaded machine, not a real failure mode.
SUBSCRIBE_TIMEOUT_S = 5.0


@contextmanager
def headless_robot(**bridge_config):
    """A FakeBridge and a Robot already connected to it, as (bridge, robot).

    For Self Checks and tests that need a robot but no simulator:

        with headless_robot() as (bridge, robot):
            robot.drive(0.1, 0.0)

    Keyword arguments set the matching FakeBridge attribute before the robot
    connects, which is required for anything Robot reads once at connect time
    from describe() -- has_gripper, has_imu, has_gyro. Knobs that only affect
    later samples can equally be set on the yielded bridge.

    Not every Self Check can use this. Ones that need real physics or a real
    world -- week 1 drives a shape and checks the odometry closes the loop --
    still need Webots.
    """
    with FakeBridge() as bridge:
        for name, value in bridge_config.items():
            # Knobs are instance attributes, so this checks the constructed
            # bridge. A typo would otherwise stage a world the caller did not
            # ask for, and the assertion that then failed would point
            # somewhere else entirely.
            if not hasattr(bridge, name):
                raise TypeError(f"FakeBridge has no knob {name!r}")
            setattr(bridge, name, value)
        with Robot(
            pub_port=bridge.pub_port, cmd_port=bridge.cmd_port, timeout_ms=1000
        ) as robot:
            # A PUB socket silently drops anything sent before the subscription
            # lands, so wait for a real message rather than sleeping a fixed
            # interval -- the latter is what breaks on a loaded machine.
            deadline = time.monotonic() + SUBSCRIBE_TIMEOUT_S
            while robot._bus.latest("sensor/joints", 100) is None:
                if time.monotonic() > deadline:
                    raise AssertionError(
                        f"fake bridge published nothing within {SUBSCRIBE_TIMEOUT_S}s"
                    )
            yield bridge, robot


SMALL = "https://isfr.tsiogkas.me/testing#"

# A hall with doors to a kitchen and a lounge, and a hatch from the lounge's
# sofa straight to the kitchen sink. The hatch is the short way from the sofa
# to the sink; blocking it leaves the long way round through the hall, and
# blocking the hall's kitchen side as well leaves no way at all.
SMALL_MAP = """
@prefix isfr: <https://isfr.tsiogkas.me/ontology/isfr#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .
@prefix : <https://isfr.tsiogkas.me/testing#> .

:hall a isfr:Room . :kitchen a isfr:Room . :lounge a isfr:Room .

:kitchen_door a isfr:Place ; isfr:inRoom :hall ;
    isfr:anchoredBy [ a isfr:GapAnchor ; isfr:width 0.9 ; isfr:joins ( :hall :kitchen ) ] .
:lounge_door a isfr:Place ; isfr:inRoom :hall ;
    isfr:anchoredBy [ a isfr:GapAnchor ; isfr:width 0.9 ; isfr:joins ( :hall :lounge ) ] .
:sink_place a isfr:Place ; isfr:inRoom :kitchen ;
    isfr:anchoredBy [ a isfr:ObjectAnchor ; isfr:anchorClass isfr:KitchenSink ] ;
    isfr:approach [ isfr:standOff 0.6 ] .
:sofa_place a isfr:Place ; isfr:inRoom :lounge ;
    isfr:anchoredBy [ a isfr:ObjectAnchor ; isfr:anchorClass isfr:Sofa ] ;
    isfr:approach [ isfr:standOff 0.8 ] .

:e1 a isfr:Edge ; isfr:from :kitchen_door ; isfr:to :sink_place ;
    isfr:hint [ isfr:x 2.0 ; isfr:y 0.5 ; isfr:yaw 1.57 ] .
:e2 a isfr:Edge ; isfr:from :kitchen_door ; isfr:to :lounge_door ;
    isfr:hint [ isfr:x -0.5 ; isfr:y 3.0 ; isfr:yaw 0.0 ] .
:e3 a isfr:Edge ; isfr:from :lounge_door ; isfr:to :sofa_place ;
    isfr:hint [ isfr:x 1.5 ; isfr:y 0.0 ; isfr:yaw 0.0 ] .
:hatch a isfr:Edge ; isfr:from :sofa_place ; isfr:to :sink_place ;
    isfr:hint [ isfr:x 4.0 ; isfr:y 0.0 ; isfr:yaw 0.0 ] .

:pick_from a isfr:MetaAction ; rdfs:label "pick-from" ;
    isfr:parameter [ isfr:parameterIndex 0 ; isfr:variable "?obj" ; isfr:parameterClass isfr:Container ] ,
                   [ isfr:parameterIndex 1 ; isfr:variable "?place" ; isfr:parameterClass isfr:Place ] ;
    isfr:step [ isfr:stepIndex 0 ; isfr:call "(place-base-for ?obj ?place)" ] ,
              [ isfr:stepIndex 1 ; isfr:call "(reach-to ?obj)" ] ,
              [ isfr:stepIndex 2 ; isfr:call "(grasp ?obj ?place)" ] .
"""


def small_map():
    """An in-memory knowledge graph of SMALL_MAP: four places, four edges, one meta-action."""
    from isfr.knowledge.graph import KnowledgeGraph

    kg = KnowledgeGraph.load()
    kg.map.parse(data=SMALL_MAP, format="turtle")
    return kg


class Scripted(Skill):
    """A skill that runs `ticks` ticks, then ends with `verdict`, logging every
    call in order (P1.6 tests). `raises_on` raises from `is_done` at that tick."""

    def __init__(
        self,
        name: str = "scripted",
        ticks: int = 1,
        verdict: Termination | None = None,
        *,
        raises_on: int | None = None,
        can_start: bool = True,
        log: list | None = None,
    ) -> None:
        self.name = name
        self.ticks = ticks
        self.verdict = verdict or Termination.succeeded()
        self.raises_on = raises_on
        self._can_start = can_start
        self.log = [] if log is None else log
        self._n = 0

    def reset(self) -> None:
        self.log.append("reset")
        self._n = 0

    def sense(self) -> dict:
        self.log.append("sense")
        return {"n": self._n}

    def can_start(self, state: dict) -> bool:
        self.log.append("can_start")
        return self._can_start

    def is_done(self, state: dict) -> Termination:
        self.log.append("is_done")
        if state["n"] == self.raises_on:
            raise RuntimeError("scripted failure")
        return self.verdict if state["n"] >= self.ticks else Termination.RUNNING

    def step(self, obs: dict) -> None:
        self.log.append("step")
        self._n += 1

    def wait(self) -> None:
        self.log.append("wait")

    def on_terminate(self, verdict: Termination) -> None:
        self.log.append(("on_terminate", verdict.outcome.name))


class StandIn(Skill):
    """Succeeds on its first tick, for a plan step whose skill is not built
    (P1.6's demonstration). The reason says so in the trace."""

    def __init__(self, name: str) -> None:
        self.name = name

    def can_start(self, state: dict) -> bool:
        return True

    def step(self, obs: dict) -> None:
        pass

    def is_done(self, state: dict) -> Termination:
        return Termination.succeeded("stand-in")


class FakeRobot:
    def __init__(self) -> None:
        self.at = Hint(1.0, -2.0, 0.7)
        self.starts: list[Hint] = []

    def pose(self) -> dict:
        return {"x": self.at.x, "y": self.at.y, "yaw": self.at.yaw}


class FakeGoTo(Skill):
    """Succeeds by moving the robot to its goal, or fails half way there."""

    name = "go-to"

    def __init__(self, robot, goal, succeeds, waits) -> None:
        self.robot, self.goal, self.succeeds, self.waits = robot, goal, succeeds, waits
        self.terminations: list[str] = []

    def reset(self) -> None:
        self.origin = self.robot.at
        self.robot.starts.append(self.origin)
        self.stepped = False

    def can_start(self, state) -> bool:
        return True

    def step(self, obs) -> None:
        assert obs["goal"] is self.goal
        self.stepped = True

    def sense(self) -> dict:
        return {"goal": self.goal}

    def wait(self) -> None:
        self.waits.append(self.goal)

    def is_done(self, state) -> Termination:
        if not self.stepped:
            return Termination.RUNNING
        if self.succeeds:
            self.robot.at = compose(self.origin, self.goal)
            return Termination.succeeded()
        self.robot.at = compose(
            self.origin, Hint(self.goal.x / 2, self.goal.y / 2, 0.3)
        )
        return Termination.failed("edge blocked")

    def on_terminate(self, verdict) -> None:
        self.terminations.append(verdict.outcome.name)
