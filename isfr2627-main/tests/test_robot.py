"""Exercises isfr.robot.Robot against isfr.testing.FakeBridge — no
Webots, no isfr_bridge binary. Bare `pytest` from the repo root works (the
root conftest.py puts isfr on sys.path)."""

import time

import pytest
import zmq

from isfr.odometry import WheelOdometry
from isfr.robot import AXLE_LENGTH, WHEEL_RADIUS, BridgeError, Robot
from isfr.testing import (
    BASIC_TIME_STEP_MS,
    GRIPPER_CLOSED_POSITION,
    GRIPPER_MAX_VELOCITY,
    GRIPPER_MOTOR_NAME,
    GRIPPER_OPEN_POSITION,
    IMAGE_HEIGHT,
    IMAGE_WIDTH,
    JOINT_LIMITS,
    LIDAR_RESOLUTION,
    MOTOR_MAX_VELOCITY,
    SUBSCRIBE_TIMEOUT_S,
    headless_robot,
)


def test_describe_lists_devices(robot):
    info = robot.describe()
    names = {d["name"] for d in info["devices"]}
    assert "arm_1_joint" in names
    assert "wheel_left_joint" in names
    assert GRIPPER_MOTOR_NAME in names
    # geometry is isfr.robot's business now, not the bridge's
    assert "wheel_radius" not in info


def test_describe_reports_basic_time_step_and_motor_limits(robot):
    info = robot.describe()
    assert info["basic_time_step"] == BASIC_TIME_STEP_MS
    motors = {d["name"]: d for d in info["devices"] if d["type"] == "motor"}
    lo, hi = JOINT_LIMITS["arm_1_joint"]
    assert motors["arm_1_joint"]["min_position"] == pytest.approx(lo)
    assert motors["arm_1_joint"]["max_position"] == pytest.approx(hi)
    assert motors["wheel_left_joint"]["max_velocity"] == pytest.approx(
        MOTOR_MAX_VELOCITY
    )


def test_joints_velocity_sets_a_named_motor_and_rejects_unknown(robot):
    reply = robot._call(
        "joints/velocity", velocities={"wheel_left_joint": 2.0, "nope": 1.0}
    )
    assert reply["results"]["wheel_left_joint"] == "ok"
    assert reply["results"]["nope"].startswith("error")
    time.sleep(0.1)
    assert robot.joints()["commanded_velocity"]["wheel_left_joint"] == pytest.approx(
        2.0
    )


def test_sensor_imu_carries_orientation_without_dead_reckoning(robot):
    imu = robot._latest("sensor/imu", timeout_ms=500)
    assert set(imu) >= {"roll", "pitch", "yaw"}
    assert "x" not in imu and "y" not in imu
    # describe() is the one source for "this world has an inertial unit" --
    # the payload no longer carries a has_imu flag to disagree with it.
    assert "has_imu" not in imu


def test_drive_applies_differential_drive_kinematics(robot):
    # Not the raw linear/angular values: the bridge (real and fake alike)
    # converts them to wheel angular velocities via TiagoBase.proto's
    # wheel radius and axle length. A test asserting the raw values would
    # pass against a fake that ignores the real protocol's arithmetic.
    robot.drive(linear=0.3, angular=-0.1)
    time.sleep(0.1)
    joints = robot.joints()
    assert joints["commanded_velocity"]["wheel_left_joint"] == pytest.approx(
        3.25076, abs=1e-4
    )
    assert joints["commanded_velocity"]["wheel_right_joint"] == pytest.approx(
        2.84061, abs=1e-4
    )


def test_drive_scales_both_wheels_down_together_past_the_motor_limit(robot):
    # Nothing else in the suite commands fast enough to trip the scale-down:
    # MOTOR_MAX_VELOCITY is 10.15 and the fastest drive() elsewhere is ~3.25
    # rad/s. linear=2.0, angular=1.0 gives raw wheel speeds of ~18.25 and
    # ~22.36 rad/s, so both are divided by ~2.20 to bring the faster one to
    # the limit -- and the ratio between them must survive, or the arc the
    # robot drives is not the one that was commanded.
    robot.drive(linear=2.0, angular=1.0)
    time.sleep(0.1)
    cv = robot.joints()["commanded_velocity"]
    left, right = cv["wheel_left_joint"], cv["wheel_right_joint"]
    assert abs(left) <= MOTOR_MAX_VELOCITY + 1e-9
    assert abs(right) <= MOTOR_MAX_VELOCITY + 1e-9
    assert right == pytest.approx(MOTOR_MAX_VELOCITY, abs=1e-4)  # faster wheel pinned
    raw_left = (2.0 - 1.0 * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
    raw_right = (2.0 + 1.0 * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
    assert right / left == pytest.approx(raw_right / raw_left)


def test_send_velocity_raises_when_the_bridge_rejects_a_motor(robot):
    # Unreachable through drive(), which only ever names the two wheels. The
    # path under test is _send_velocity turning a per-motor rejection reply
    # into an exception, so a private call at an unknown motor is the probe.
    with pytest.raises(BridgeError, match="velocity command rejected"):
        robot._send_velocity({"no_such_motor": 0.0})


def test_gripper_verbs_raise_in_a_world_with_no_gripper():
    with headless_robot(has_gripper=False) as (_, r):
        # _gripper_motor resolves to None from describe(), so the verb
        # raises before anything crosses the wire.
        with pytest.raises(BridgeError, match="no gripper motor"):
            r.gripper_close()
        # No finger sensor in sensor/joints.positions either.
        with pytest.raises(BridgeError, match="no finger position sensor"):
            r.gripper_position()


def test_set_joints_accepts_a_position_motor(robot):
    results = robot.set_joints({"arm_1_joint": 1.2})
    assert results["arm_1_joint"] == "ok"
    time.sleep(0.1)
    assert robot.joints()["positions"]["arm_1_joint"] == pytest.approx(1.2)


def test_set_joints_clamps_to_the_motors_limits(robot):
    lo, hi = JOINT_LIMITS["arm_1_joint"]
    results = robot.set_joints({"arm_1_joint": hi + 10})
    assert results["arm_1_joint"] == "ok"
    time.sleep(0.1)
    assert robot.joints()["positions"]["arm_1_joint"] == pytest.approx(hi)
    assert lo < hi  # sanity: the fixture's limits are a real range, not degenerate


def test_set_joints_raises_by_default_on_a_rejected_joint(robot):
    with pytest.raises(BridgeError):
        robot.set_joints({"wheel_left_joint": 1.0})


def test_set_joints_non_strict_returns_the_error_string(robot):
    results = robot.set_joints({"wheel_left_joint": 1.0}, strict=False)
    assert results["wheel_left_joint"].startswith("error")


def test_set_joints_rejects_the_gripper_motor(robot):
    results = robot.set_joints({GRIPPER_MOTOR_NAME: 0.5}, strict=False)
    assert results[GRIPPER_MOTOR_NAME].startswith("error")


def test_gripper_open_close_stop_do_not_raise(robot):
    robot.gripper_open()
    robot.gripper_close()
    robot.gripper_stop()


def test_describe_reports_the_gripper_finger_range(robot):
    # A grasp skill reads the finger's travel from describe() rather than
    # hardcoding it. Measured against real Webots (P1.2 task A): [0, 0.8],
    # max_velocity 2.0 -- the finger is bounded where the wheels are not.
    motors = {d["name"]: d for d in robot.describe()["devices"] if d["type"] == "motor"}
    finger = motors[GRIPPER_MOTOR_NAME]
    assert finger["min_position"] == pytest.approx(GRIPPER_OPEN_POSITION)
    assert finger["max_position"] == pytest.approx(GRIPPER_CLOSED_POSITION)
    assert finger["max_velocity"] == pytest.approx(GRIPPER_MAX_VELOCITY)
    assert GRIPPER_CLOSED_POSITION > 0.5  # the pre-fix 0.045 would fail every skill


def test_gripper_limits_returns_open_then_closed(robot):
    open_pos, closed_pos = robot.gripper_limits()
    assert open_pos == pytest.approx(GRIPPER_OPEN_POSITION)
    assert closed_pos == pytest.approx(GRIPPER_CLOSED_POSITION)
    assert open_pos < closed_pos  # gripper_close() drives open -> closed


def test_gripper_limits_raises_without_a_gripper():
    with (
        headless_robot(has_gripper=False) as (_, r),
        pytest.raises(BridgeError, match="no gripper motor"),
    ):
        r.gripper_limits()


def test_gripper_limits_raises_on_a_describe_without_limits(robot, monkeypatch):
    monkeypatch.setattr(
        robot, "_motors", lambda: {GRIPPER_MOTOR_NAME: {"max_velocity": 2.0}}
    )
    with pytest.raises(BridgeError, match="no min_position"):
        robot.gripper_limits()


def test_gripper_closing_on_nothing_travels_to_the_stop(robot):
    # The grasp skill's FAILURE signal: an unobstructed finger runs all the
    # way to max_position. SUCCESS -- stalling short -- needs an object, and
    # is exercised against the obstruction knob in test_skills.py.
    robot.gripper_close()
    robot.sleep(2.5)  # a full close is ~2s of sim time at 0.4 rad/s
    assert robot.gripper_position() == pytest.approx(GRIPPER_CLOSED_POSITION, abs=0.01)


def test_gripper_obstruction_stalls_the_closing_finger_short_of_the_stop(robot, bridge):
    # grasp_obstruction stands in for an object between the jaws: the
    # closing finger stops there, not at max_position. This is what makes
    # the grasp skill's SUCCESS termination reachable with no Webots.
    bridge.grasp_obstruction = 0.4
    robot.gripper_close()
    robot.sleep(2.5)
    pos = robot.gripper_position()
    assert pos == pytest.approx(0.4, abs=0.02)
    assert pos < GRIPPER_CLOSED_POSITION - 0.05  # measurably short of the stop


def test_gripper_close_then_stop_freezes_the_finger(robot):
    robot.gripper_close()
    time.sleep(0.1)
    assert robot.gripper_position() > 0.0  # the finger responded
    robot.gripper_stop()
    time.sleep(0.1)
    held = robot.gripper_position()
    time.sleep(0.1)
    assert robot.gripper_position() == pytest.approx(held)  # frozen after stop


def test_time_returns_advancing_simulation_seconds(robot):
    t0 = robot.time()
    time.sleep(0.1)
    assert robot.time() > t0


def test_sleep_advances_simulation_time_free_running(robot):
    tick = BASIC_TIME_STEP_MS / 1000
    start = robot.time()
    robot.sleep(0.2)
    elapsed = robot.time() - start
    assert elapsed >= 0.2 - tick
    assert elapsed < 0.2 + 10 * tick  # overshoots by at most a sample or two


def test_sleep_steps_the_simulator_in_sync_mode(robot):
    robot.pose()
    robot.sync(True)
    start = robot.time()
    robot.sleep(5 * BASIC_TIME_STEP_MS / 1000)
    assert robot.time() - start >= 5 * BASIC_TIME_STEP_MS / 1000


def test_sleep_raises_when_the_simulation_clock_stalls(robot, bridge):
    bridge.freeze_time = True
    with pytest.raises(BridgeError, match="not advanced"):
        robot.sleep(0.1)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_sleep_rejects_a_non_finite_duration(robot, bad):
    # inf loops forever, nan makes `last < target` false so the call returns
    # instantly having waited for nothing — both are caller mistakes, caught
    # like drive()'s non-finite guard rather than misbehaving silently.
    with pytest.raises(BridgeError, match="seconds must be finite"):
        robot.sleep(bad)


def test_sleep_reports_a_stopped_clock_rather_than_a_topic_timeout(robot, bridge):
    # A bridge that publishes nothing at all (dead process, or a world paused
    # inside robot->step()) makes the clock read fail a full second before
    # the 2s stall guard. sleep() must name that, not surface the raw
    # "no 'sensor/joints' message received within 1000ms".
    bridge.stop()
    with pytest.raises(BridgeError, match="simulation clock stopped"):
        robot.sleep(0.1)


def test_wait_for_sample_returns_the_next_tick_free_running(robot):
    first = robot.joints()["tick"]
    nxt = robot.wait_for_sample()
    assert nxt["tick"] > first


def test_reads_after_wait_for_sample_return_its_tick_free_running(robot):
    # Ticks keep arriving meanwhile; a second read of sensor/joints in the
    # same control step must not wait for one of them (DECISIONS.md,
    # 2026-10-08).
    header = robot.wait_for_sample()
    time.sleep(0.05)
    assert robot.time() == header["time"]
    assert robot.joints()["tick"] == header["tick"]
    assert robot.pose()["tick"] == header["tick"]
    assert robot.time() == header["time"]
    assert robot.scan()["tick"] >= header["tick"]


def test_reads_stay_fresh_without_wait_for_sample_free_running(robot):
    robot.sleep(0.05)
    first = robot.time()
    time.sleep(0.05)
    assert robot.time() > first


def test_sleep_moves_the_tick_reads_return_after_wait_for_sample(robot):
    tick = BASIC_TIME_STEP_MS / 1000
    robot.wait_for_sample()
    robot.scan()
    start = robot.time()
    robot.sleep(0.2)
    now = robot.time()
    assert now >= start + 0.2 - tick
    assert robot.scan()["tick"] >= robot.joints()["tick"]


def test_wait_for_sample_steps_the_simulator_in_sync_mode(robot, bridge):
    robot.pose()
    robot.sync(True)
    time.sleep(0.05)  # let the mode switch settle, as the other sync tests do
    before = bridge.tick_count
    header = robot.wait_for_sample()
    assert bridge.tick_count == before + 1  # exactly one tick, not free-running
    assert header["tick"] == bridge.tick_count


def test_wait_for_sample_raises_on_a_dead_bridge(robot, bridge):
    robot.joints()
    bridge.stop()
    # A few samples may still be queued in the SUB buffer; once they drain,
    # nothing more is coming, so the call must raise rather than hang.
    with pytest.raises(BridgeError, match="simulation clock stopped"):
        while True:
            robot.wait_for_sample(timeout_ms=200)


def test_pose_has_expected_fields(robot):
    pose = robot.pose()
    assert set(pose) >= {
        "x",
        "y",
        "yaw",
        "roll",
        "pitch",
        "has_imu",
        "commanded_linear_velocity",
        "commanded_angular_velocity",
    }


def test_pose_integrates_forward_motion_from_the_wheel_encoders(robot):
    start = robot.pose()
    robot.drive(linear=0.2, angular=0.0)
    robot.sleep(0.5)
    robot.drive(linear=0.0, angular=0.0)
    moved = robot.pose()
    # Driving straight: x advances, y barely moves, heading stays ~0.
    assert moved["x"] - start["x"] > 0.02
    assert abs(moved["y"] - start["y"]) < 1e-3
    assert moved["has_imu"] is True


def test_free_running_pose_after_a_blind_sleep_tracks_the_curved_path(robot):
    # joints(), time() and sleep() ingest wheel samples without ever reading
    # sensor/imu, so a loop that drives and sleeps but never calls pose()
    # must still fold each sample against a live heading -- not one frozen
    # at the value cached before the turn began. A stale heading integrates
    # the whole arc straight ahead, leaving y at ~0.
    t0 = robot.pose()["time"]
    robot.drive(linear=0.3, angular=0.8)
    robot.sleep(1.0)  # deliberately no pose() call in here
    robot.drive(0.0, 0.0)
    robot.sleep(0.1)  # let the stop reach the encoders
    blind = robot.pose()
    ends = robot.joints()["positions"]

    # Re-integrate the same encoder history at fine granularity, with the
    # heading the fake derived from those same wheels -- what a pose() every
    # loop iteration would have produced.
    dt = BASIC_TIME_STEP_MS / 1000
    steps = max(1, round((blind["time"] - t0) / dt))
    reference = WheelOdometry(WHEEL_RADIUS, AXLE_LENGTH)
    left_end = ends["wheel_left_joint_sensor"]
    right_end = ends["wheel_right_joint_sensor"]
    for i in range(steps + 1):
        frac = i / steps
        la, ra = left_end * frac, right_end * frac
        reference.update(la, ra, (ra - la) * WHEEL_RADIUS / AXLE_LENGTH)

    assert blind["y"] > 0.05  # a heading frozen at ~0 would leave this at ~0
    assert blind["x"] == pytest.approx(reference.x, abs=0.03)
    assert blind["y"] == pytest.approx(reference.y, abs=0.03)
    assert blind["yaw"] == pytest.approx(reference.yaw, abs=0.05)


def test_imu_world_never_dead_reckons_the_wheel_odometry(robot, monkeypatch):
    # With an inertial unit present, WheelOdometry must always be handed a
    # real heading: either it has this tick's yaw or it skips the sample.
    # It must never be fed None, which makes it dead reckon yaw from the
    # encoders while pose() still reports has_imu: True.
    headings = []
    inner = robot._odometry.update

    def spy(left, right, heading=None):
        headings.append(heading)
        return inner(left, right, heading)

    monkeypatch.setattr(robot._odometry, "update", spy)
    robot.drive(linear=0.2, angular=0.4)
    robot.sleep(0.5)  # many joints ingests, none of which read pose()
    robot.pose()
    assert headings  # it did integrate something
    assert all(h is not None for h in headings)


def test_pose_dead_reckons_when_the_world_has_no_imu():
    with headless_robot(has_imu=False) as (_, r):
        pose = r.pose()
        assert pose["has_imu"] is False
        assert "x" in pose and "yaw" in pose


def test_pose_surfaces_a_gyro_reading_in_a_world_with_no_inertial_unit():
    # isfr_bridge publishes sensor/imu whenever the world has any inertial
    # device, but pose() used to read the topic only for an inertial unit --
    # so a gyro-only world never delivered angular_velocity. pose() must
    # surface it while still reporting has_imu False (yaw is dead reckoned).
    with headless_robot(has_imu=False, has_gyro=True) as (_, r):
        pose = r.pose()
        assert pose["has_imu"] is False
        assert "angular_velocity" in pose


def test_sync_mode_odometry_matches_a_hand_integration(robot):
    # step() folds exactly one encoder sample per tick, so the client's
    # pose after N steps of a constant drive equals a direct integration of
    # the same wheel deltas — this is the "bit-identical to the old bridge"
    # property.
    robot.pose()
    robot.sync(True)
    reference = WheelOdometry(WHEEL_RADIUS, AXLE_LENGTH)
    j0 = robot.joints()
    reference.update(
        j0["positions"]["wheel_left_joint_sensor"],
        j0["positions"]["wheel_right_joint_sensor"],
        robot._latest("sensor/imu", 500)["yaw"],
    )
    robot.drive(linear=0.15, angular=0.3)
    for _ in range(10):
        robot.step()
        j = robot.joints()
        reference.update(
            j["positions"]["wheel_left_joint_sensor"],
            j["positions"]["wheel_right_joint_sensor"],
            robot._latest("sensor/imu", 500)["yaw"],
        )
    pose = robot.pose()
    assert pose["x"] == pytest.approx(reference.x)
    assert pose["y"] == pytest.approx(reference.y)
    assert pose["yaw"] == pytest.approx(reference.yaw)


def test_sonar_returns_time_and_named_values(robot):
    sonar = robot.sonar()
    assert "time" in sonar
    assert sonar["values"] == {"base_sonar_01_link": pytest.approx(1.0)}


def test_scan_returns_ranges_matching_its_own_header(robot):
    scan = robot.scan()
    assert len(scan["ranges"]) == LIDAR_RESOLUTION
    expected_increment = (scan["angle_max"] - scan["angle_min"]) / (
        LIDAR_RESOLUTION - 1
    )
    assert scan["angle_increment"] == pytest.approx(expected_increment)


def test_camera_shape_dtype_and_writability(robot):
    frame = robot.camera()
    assert frame.shape == (IMAGE_HEIGHT, IMAGE_WIDTH, 4)
    assert frame.dtype.name == "uint8"
    frame[0, 0, 0] = 255  # np.frombuffer alone would raise: read-only view


def test_depth_shape_dtype_and_writability(robot):
    frame = robot.depth()
    assert frame.shape == (IMAGE_HEIGHT, IMAGE_WIDTH)
    assert frame.dtype.name == "float32"
    assert frame[0, 0] == pytest.approx(2.5)
    frame[0, 0] = 0.0  # np.frombuffer alone would raise: read-only view


def test_depth_stamped_returns_the_frame_with_its_simulation_time(robot):
    t, frame = robot.depth_stamped()
    assert frame.shape == (IMAGE_HEIGHT, IMAGE_WIDTH)
    assert 0.0 < t <= robot.time()


def test_reading_after_a_gap_returns_the_newest_sample_not_the_oldest_queued(
    robot_and_bridge,
):
    # isfr/bus.py's subscribers conflate (see its module docstring) —
    # without that, a client that falls behind would see the oldest
    # still-queued sample, not the newest.
    #
    # Wait on the bridge's own tick count, never on wall-clock time: how many
    # ticks a 0.15 s sleep buys is the scheduler's decision, and on a loaded
    # machine the ~15 this used to assume collapse to two.
    bridge, robot = robot_and_bridge
    seen = robot.pose()["tick"]  # level with the stream before the gap
    deadline = time.monotonic() + SUBSCRIBE_TIMEOUT_S
    while bridge.tick_count < seen + 10:  # let a real backlog build
        assert time.monotonic() < deadline, "the bridge stopped publishing"
        time.sleep(0.005)
    newest = bridge.tick_count
    read = robot.pose()["tick"]
    # Conflation hands back what the bridge has just published. A queueing
    # subscriber would hand back seen + 1, the oldest of the backlog, so
    # anything past the backlog's midpoint distinguishes the two even when
    # delivery of the last tick or two is still in flight.
    assert read > (seen + newest) // 2


def test_bus_latest_after_skips_the_tick_already_seen(robot):
    # latest_after is the transport primitive under Robot.wait_for_sample:
    # given the newest tick a caller already has, it blocks past it rather
    # than handing back the same one. Draining still applies, so what comes
    # back is the newest available, not merely the next.
    header, _ = robot._bus.latest("sensor/joints", 1000)
    seen = header["tick"]
    newer, _ = robot._bus.latest_after("sensor/joints", seen, 1000)
    assert newer["tick"] > seen


def test_bus_latest_after_returns_none_when_nothing_newer_arrives(robot, bridge):
    header, _ = robot._bus.latest("sensor/joints", 1000)
    bridge.stop()
    assert robot._bus.latest_after("sensor/joints", header["tick"], 200) is None


def test_bus_latest_after_non_blocking_poll(robot):
    # timeout_ms=0 must return promptly rather than block — a caller
    # polling rather than waiting.
    start = time.monotonic()
    result = robot._bus.latest_after("sensor/joints", 0, 0)
    assert time.monotonic() - start < 0.5
    if result is not None:
        assert result[0]["tick"] > 0
    else:
        # Free-running publishes every ~10ms; retry until one lands.
        deadline = time.monotonic() + 5.0
        while result is None:
            assert time.monotonic() < deadline
            result = robot._bus.latest_after("sensor/joints", 0, 0)
        assert result[0]["tick"] > 0


def test_topic_timeout_raises_bridge_error(robot):
    with pytest.raises(BridgeError):
        robot._latest("sensor/nonexistent", timeout_ms=50)


def test_unreachable_bridge_raises_bridge_error():
    # Nothing bound to this port.
    with Robot(cmd_port=1, timeout_ms=200) as r, pytest.raises(BridgeError):
        r.describe()


def test_sync_mode_advances_only_on_step(robot, bridge):
    # A SUB socket only receives what is published after its subscription
    # has propagated to the publisher; free-running ticks constantly, so any
    # read establishes it within the timeout, but sync mode ticks exactly
    # once per step() — reading at least once before switching avoids a race
    # against the single tick that follows the first step().
    robot.pose()
    robot.sync(True)
    time.sleep(0.05)  # let the mode switch itself settle

    robot.step()
    # step() returns only once the fake has ticked and published; the read
    # right after must reflect that tick with no sleep.
    ticks_after_one_step = bridge.tick_count
    assert robot.pose()["time"] == pytest.approx(bridge.tick_count * 0.032)

    # No further step() yet, well inside the fake bridge's own sync-timeout
    # fallback (2000ms, matching isfr_bridge.cpp) — no further tick.
    time.sleep(0.1)
    assert bridge.tick_count == ticks_after_one_step

    robot.step()
    time.sleep(0.05)
    assert bridge.tick_count == ticks_after_one_step + 1


def test_sync_mode_repeat_read_of_a_topic_returns_the_cached_sample(robot):
    # In sync mode the bridge publishes exactly one message per topic per
    # step(), and Bus.latest drains the queue. Without a per-topic cache the
    # second pose() in a control step (or one inside a helper the caller also
    # calls) would block for a message that never comes and raise.
    robot.pose()
    robot.sync(True)
    robot.step()
    first = robot.pose()
    second = robot.pose()
    assert first["tick"] == second["tick"]
    assert first["time"] == second["time"]


def test_sync_mode_camera_read_does_not_need_a_frame_at_the_current_tick(robot, bridge):
    # Camera and depth refresh on a schedule, not every step (the real bridge
    # throttles to IMAGE_SAMPLING_MS). A sync-mode camera() must return the
    # freshest frame available as of the current step, not raise because no
    # frame carries the exact current tick.
    bridge.image_every = 5
    robot.sync(True)
    robot.step()
    while robot.tick % 5 == 0:  # land on a step with no fresh frame
        robot.step()
    frame = robot.camera()
    assert frame.shape == (IMAGE_HEIGHT, IMAGE_WIDTH, 4)
    depth = robot.depth()
    assert depth.shape == (IMAGE_HEIGHT, IMAGE_WIDTH)


def test_sync_mode_read_reports_the_stepped_to_tick(robot, bridge):
    robot.pose()
    robot.sync(True)
    robot.step()
    assert robot.pose()["tick"] == bridge.tick_count
    robot.step()
    assert robot.pose()["tick"] == bridge.tick_count


# Rays per fake scan for the two tests below: ~100 KB of JSON per message, so
# an unread topic fills the SUB queue, the TCP buffers and the publisher's
# SNDHWM within a hundred-odd messages on any OS, as a real 667-ray Hokuyo
# scan (~12 KB) does in about eighty.
FILLING_SCAN_RAYS = 20_000


def test_sync_mode_reads_a_topic_left_unread_for_many_steps():
    # Regression (2026-09-11, real Webots): stepping ~80 times in sync mode
    # without reading scan(), then reading it once, raised "no 'sensor/scan'
    # message at tick >= N". The unread messages backed up until the
    # bridge's PUB socket reached its SNDHWM, and PUB drops the *new* message
    # there, so the current tick's sample was never delivered — and sync
    # mode never publishes it again.
    with headless_robot(lidar_resolution=FILLING_SCAN_RAYS) as (_, r):
        r.sync(True)
        for _ in range(400):
            r.step()
        assert r.scan()["tick"] == r.tick


def test_free_running_read_after_an_idle_gap_is_fresh():
    # The same backlog, free-running: a topic left unread past the queues'
    # capacity held only its oldest messages, so the next read returned a
    # sample seconds old rather than one just published.
    with headless_robot(lidar_resolution=FILLING_SCAN_RAYS) as (bridge, r):
        r.scan()
        time.sleep(3.0)
        scan = r.scan()
        assert bridge.tick_count - scan["tick"] <= 10


def test_step_raises_after_the_bridge_falls_back_to_free_running(robot):
    robot.pose()
    robot.sync(True)
    robot.step()
    # The fake drops sync after SYNC_TIMEOUT_MS (2000) without a step, exactly
    # as isfr_bridge.cpp does; the next step() must surface that rather than
    # let the client believe it is still stepping deterministically.
    time.sleep(2.5)
    with pytest.raises(BridgeError, match="dropped out of sync"):
        robot.step()


def test_camera_rejects_a_frame_shorter_than_its_header(robot, bridge):
    bridge.truncate_images = True
    time.sleep(0.1)  # let a few truncated frames become the newest queued
    with pytest.raises(BridgeError, match="camera frame is"):
        robot.camera()


def test_depth_rejects_a_frame_shorter_than_its_header(robot, bridge):
    bridge.truncate_images = True
    time.sleep(0.1)
    with pytest.raises(BridgeError, match="depth frame is"):
        robot.depth()


def test_headerless_message_raises_bridge_error(robot, bridge):
    bridge.emit_headerless_message = True
    time.sleep(0.1)
    with pytest.raises(BridgeError, match="no JSON header"):
        robot.pose()


def test_wrong_typed_field_is_rejected_and_the_bridge_keeps_serving(robot):
    with pytest.raises(BridgeError):
        robot.set_joints({"arm_1_joint": "up"})
    # The fake must not have died on the ValueError — a following command
    # still gets an answer, matching the real bridge's serve_one guard.
    # _call, not describe(): describe() is cached and would answer offline.
    assert "arm_1_joint" in {d["name"] for d in robot._call("describe")["devices"]}


def test_non_finite_command_fails_locally_naming_the_field(robot):
    with pytest.raises(BridgeError, match="invalid 'drive'"):
        robot.drive(linear=float("nan"), angular=0.0)
    # Still serving — nothing crossed the wire.
    assert robot._call("describe")["ok"]


def test_raw_malformed_json_gets_a_malformed_json_reply(bridge):
    ctx = zmq.Context.instance()
    sock = ctx.socket(zmq.REQ)
    sock.setsockopt(zmq.LINGER, 0)
    sock.setsockopt(zmq.RCVTIMEO, 1000)
    sock.connect(f"tcp://127.0.0.1:{bridge.cmd_port}")
    try:
        sock.send(b"{not json")
        reply = sock.recv_json()
    finally:
        sock.close(0)
    assert reply["ok"] is False
    assert "malformed JSON" in reply["error"]
