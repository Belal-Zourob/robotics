"""The local control step (docs/specs/2026-10-04-p1.3d-go-to-obstacles.md, 5.2 to 5.5)."""

import math

import numpy as np

from isfr.envs import local, scan_memory, tubes
from isfr.envs.base import N_BEAMS, Pose, _ranges
from isfr.envs.goto import GOAL_CLIP, action_to_velocity
from tests.scan_fixtures import (
    GEOMETRY,
    camera_wall,
    open_scan,
    ring,
    scan_of,
    wall_ahead,
)

# --- shield


def test_velocity_to_action_inverts_action_to_velocity():
    for v, w in ((0.0, 0.0), (0.4, 0.8), (-0.2, -0.8), (0.1, 0.3)):
        assert np.allclose(action_to_velocity(local.velocity_to_action(v, w)), (v, w))


def _shield(s, horizon=local.SHIELD_HORIZON):
    ts = tubes.TubeSet(s)
    r = _ranges(s)
    return local.Shield(ts, horizon), r, ts.free(r)


def test_shield_passes_a_free_command():
    shield, r, free = _shield(open_scan())
    assert shield.filter(0.3, 0.2, r, free) == (0.3, 0.2, False)


def test_shield_replaces_a_command_into_a_wall():
    shield, r, free = _shield(wall_ahead(0.6))
    v, w, replaced = shield.filter(0.4, 0.0, r, free)
    assert replaced and (v, w) != (0.4, 0.0)


def test_shield_turns_in_place_when_no_tube_is_free():
    shield, r, free = _shield(ring(0.33))
    assert shield.filter(0.2, 0.0, r, free) == (0.0, local.ESCAPE_RATE, True)
    # The side is kept while no tube is free.
    assert shield.filter(0.2, -0.8, r, free) == (0.0, local.ESCAPE_RATE, True)


def test_shield_stops_when_no_tube_is_free_and_a_turn_is_not_clear():
    shield, r, free = _shield(ring(0.33))
    assert shield.filter(0.2, 0.0, r, free, turn_clear=False) == (0.0, 0.0, True)


def test_shield_refuses_a_turn_in_place_that_is_not_clear():
    shield, r, free = _shield(open_scan())
    assert shield.filter(0.0, 0.5, r, free, turn_clear=False) == (0.0, 0.0, True)


def test_the_turn_is_not_clear_with_a_held_hit_within_the_sweep():
    class Still:
        def predict(self, obs, deterministic=True):
            return local.velocity_to_action(0.0, 0.0), None

    open_ranges = _ranges(open_scan())
    for wall, clear in ((0.58, False), (0.66, True)):
        # Seen from 0.3 m back: the wall lies at x = wall - 0.3 from the axle now.
        d = local.EdgeDriver(Still())
        d.act(wall_ahead(wall), Pose(-0.3, 0.0, 0.0), Pose(3.0, 0.0, 0.0), 0.0)
        assert d.turn_clear(open_ranges, Pose(0.0, 0.0, 0.0)) == clear


def test_shield_passes_a_turn_in_place():
    shield, r, free = _shield(ring(0.33))
    assert shield.filter(0.0, 0.5, r, free) == (0.0, 0.5, False)


def test_shield_passes_a_reverse_the_memory_clears():
    s = open_scan()
    m = scan_memory.ScanMemory()
    # 1.5 m back: the reverse over the horizon sweeps 0.2 m, plus the base's rear
    # half, and must stay beyond the remembered lidar's 0.2 m minimum range.
    m.add(s, Pose(-0.5, 0.0, 0.0), 0.0)
    shield, r, _ = _shield(s)
    now = Pose(1.0, 0.0, 0.0)
    free = shield.tubes.free(r, m, now)
    assert shield.filter(-0.2, 0.0, r, free, m, now) == (-0.2, 0.0, False)


def test_shield_does_not_count_a_command_it_keeps():
    # The 1.5 s check fails here, and the nearest free tube is the same 1.0 s
    # reverse the policy asked for.
    s = open_scan()
    m = scan_memory.ScanMemory()
    m.add(s, Pose(0.0, 0.0, 0.0), 0.0)
    shield, r, _ = _shield(s, 1.5)
    now = Pose(1.0, 0.0, 0.0)
    free = shield.tubes.free(r, m, now)
    assert not shield.tubes.check(shield.tubes.arc(-0.2, 0.0, 1.5), r, m, now)
    assert shield.filter(-0.2, 0.0, r, free, m, now) == (-0.2, 0.0, False)


# --- progress monitor


def _first(monitor, trace):
    for t, d, ok in trace:
        reason = monitor.update(t, d, ok)
        if reason:
            return t, reason
    return None


EXPLICIT = {
    "progress": 0.2,
    "window": 10.0,
    "no_tube": 3.0,
    "settle": 10.0,
    "grace": 0.0,
}


def test_monitor_blocks_an_edge_without_progress():
    m = local.ProgressMonitor(local.Limits(**EXPLICIT))
    m.reset(0.0)
    t, reason = _first(m, [(0.1 * i, 2.0, True) for i in range(200)])
    assert reason == "edge blocked" and 9.9 <= t <= 10.3


def test_monitor_ignores_progress_during_the_grace_period():
    m = local.ProgressMonitor(
        local.Limits(**{**EXPLICIT, "grace": 5.0, "timeout": 100.0})
    )
    m.reset(0.0)
    arc = [(0.1 * i, 2.0 + 0.004 * i, True) for i in range(50)]
    drive = [(0.1 * i, 2.2 - 0.025 * (i - 50), True) for i in range(50, 200)]
    assert _first(m, arc + drive) is None


def test_monitor_window_runs_from_the_end_of_the_grace_period():
    m = local.ProgressMonitor(local.Limits(**{**EXPLICIT, "grace": 5.0}))
    m.reset(0.0)
    t, reason = _first(m, [(0.1 * i, 2.0, True) for i in range(300)])
    assert reason == "edge blocked" and 14.9 <= t <= 15.3


def test_monitor_grace_runs_from_the_first_update():
    m = local.ProgressMonitor(local.Limits(**{**EXPLICIT, "grace": 5.0}))
    m.reset(0.0)
    t, reason = _first(m, [(3.0 + 0.1 * i, 2.0, True) for i in range(300)])
    assert reason == "edge blocked" and 17.9 <= t <= 18.3


def test_monitor_blocks_on_no_tube_during_the_grace_period():
    m = local.ProgressMonitor(local.Limits(**{**EXPLICIT, "grace": 5.0}))
    m.reset(0.0)
    t, reason = _first(m, [(0.1 * i, 2.0, i < 10) for i in range(100)])
    assert reason == "edge blocked" and 3.9 <= t <= 4.2


def test_monitor_lets_steady_progress_run():
    m = local.ProgressMonitor(local.Limits(**{**EXPLICIT, "timeout": 100.0}))
    m.reset(0.0)
    trace = [(0.1 * i, 6.0 - 0.025 * i, True) for i in range(200)]
    assert _first(m, trace) is None


def test_monitor_blocks_when_no_tube_is_free():
    m = local.ProgressMonitor(local.Limits(**EXPLICIT))
    m.reset(0.0)
    trace = [(0.1 * i, 6.0 - 0.025 * i, i < 10) for i in range(100)]
    t, reason = _first(m, trace)
    assert reason == "edge blocked" and 3.9 <= t <= 4.2


def test_monitor_reports_a_stall_near_the_goal():
    m = local.ProgressMonitor(local.Limits(**EXPLICIT))
    m.reset(0.0)
    t, reason = _first(m, [(0.1 * i, 0.3, True) for i in range(200)])
    assert reason == "did not settle" and 9.9 <= t <= 10.2


def test_monitor_times_out():
    m = local.ProgressMonitor(local.Limits(**{**EXPLICIT, "timeout": 5.0}))
    m.reset(0.0)
    trace = [(0.1 * i, 6.0 - 0.025 * i, True) for i in range(100)]
    t, reason = _first(m, trace)
    assert reason == "timeout" and 4.9 <= t <= 5.1


# --- edge driver


class Recorder:
    """A policy that drives nowhere and records what it was shown."""

    def __init__(self):
        self.seen = []

    def predict(self, obs, deterministic=True):
        self.seen.append(obs)
        return local.velocity_to_action(0.0, 0.0), None


def test_driver_shows_the_policy_a_point_along_a_tube():
    policy = Recorder()
    d = local.EdgeDriver(policy)
    d.reset(0.0)
    d.act(open_scan(), Pose(0.0, 0.0, 0.0), Pose(3.0, 0.0, 0.0), 0.0)
    goal = policy.seen[-1][N_BEAMS : N_BEAMS + 2] * GOAL_CLIP
    assert np.allclose(goal, (local.LOOKAHEAD, 0.0), atol=1e-6)


def _wall_left_ahead() -> dict:
    """A wall 0.55 m ahead of the base centre, from y = 0 to y = 0.6 m."""
    from isfr.envs.base import LIDAR_OFFSET

    lx = 0.55 - LIDAR_OFFSET[0]

    def dist(a):
        if math.cos(a) < 1e-6 or not 0.0 <= lx * math.tan(a) <= 0.6:
            return math.inf
        return lx / math.cos(a)

    return scan_of(dist)


def test_driver_keeps_the_target_off_the_base_beside_a_wall():
    # docs/specs/2026-10-09-p1.3d-tube-sequences.md, R1: the single tube whose
    # end lies nearest the goal is a 1 s tube, which put the target 0.19 m out.
    policy = Recorder()
    d = local.EdgeDriver(policy)
    d.reset(0.0)
    d.act(_wall_left_ahead(), Pose(0.0, 0.0, 0.0), Pose(3.0, -1.0, 0.0), 0.0)
    x, y = policy.seen[-1][N_BEAMS : N_BEAMS + 2] * GOAL_CLIP
    assert y < 0.0 and 0.4 < math.hypot(x, y) <= local.LOOKAHEAD + 1e-6


def test_driver_aims_straight_at_a_goal_in_front_of_a_wall():
    # Section 2.4 of the spec: the straight tube that ends at the goal cannot
    # continue into the wall, so as a sequence it is not free.
    policy = Recorder()
    d = local.EdgeDriver(policy)
    d.reset(0.0)
    d.act(wall_ahead(1.0), Pose(0.0, 0.0, 0.0), Pose(0.6, 0.0, 0.0), 0.0)
    goal = policy.seen[-1][N_BEAMS : N_BEAMS + 2] * GOAL_CLIP
    assert np.allclose(goal, (local.LOOKAHEAD, 0.0), atol=1e-6)


def test_driver_shows_the_goal_when_no_sequence_is_free():
    # R2.
    policy = Recorder()
    d = local.EdgeDriver(policy)
    d.reset(0.0)
    d.act(ring(0.33), Pose(0.0, 0.0, 0.0), Pose(3.0, 0.0, 0.0), 0.0)
    goal = policy.seen[-1][N_BEAMS : N_BEAMS + 2] * GOAL_CLIP
    assert np.allclose(goal, (3.0, 0.0), atol=1e-6)


def test_driver_shows_the_real_goal_within_the_handover():
    policy = Recorder()
    d = local.EdgeDriver(policy)
    d.reset(0.0)
    d.act(open_scan(), Pose(0.0, 0.0, 0.0), Pose(0.4, 0.1, 0.0), 0.0)
    goal = policy.seen[-1][N_BEAMS : N_BEAMS + 2] * GOAL_CLIP
    assert np.allclose(goal, (0.4, 0.1), atol=1e-6)


def test_driver_counts_substitutions():
    class Forward(Recorder):
        def predict(self, obs, deterministic=True):
            return local.velocity_to_action(0.4, 0.0), None

    d = local.EdgeDriver(Forward())
    d.reset(0.0)
    v, w = d.act(wall_ahead(0.6), Pose(0.0, 0.0, 0.0), Pose(3.0, 0.0, 0.0), 0.0)
    assert d.steps == 1 and d.substitutions == 1 and (v, w) != (0.4, 0.0)


def test_driver_does_not_shield_within_the_handover():
    class Forward(Recorder):
        def predict(self, obs, deterministic=True):
            return local.velocity_to_action(0.4, 0.0), None

    d = local.EdgeDriver(Forward())
    d.reset(0.0)
    v, w = d.act(wall_ahead(0.6), Pose(0.0, 0.0, 0.0), Pose(0.4, 0.0, 0.0), 0.0)
    assert d.substitutions == 0
    assert np.allclose((v, w), (0.4, 0.0))


def test_driver_stops_for_a_wall_inside_the_minimum_range():
    # Seen 0.66 m ahead from 0.3 m back; at the base's pose now it lies 0.16 m
    # from the lidar, where the scan reads inf.
    class Forward(Recorder):
        def predict(self, obs, deterministic=True):
            return local.velocity_to_action(0.1, 0.0), None

    d = local.EdgeDriver(Forward())
    d.reset(0.0)
    goal = Pose(3.0, 0.0, 0.0)
    d.act(wall_ahead(0.66), Pose(-0.3, 0.0, 0.0), goal, 0.0)
    v, _ = d.act(open_scan(), Pose(0.0, 0.0, 0.0), goal, 0.3)
    assert v <= 0.0 and d.substitutions == 1


def test_driver_shields_against_camera_points():
    class Forward(Recorder):
        def predict(self, obs, deterministic=True):
            return local.velocity_to_action(0.4, 0.0), None

    d = local.EdgeDriver(Forward())
    d.reset(0.0)
    camera_wall(d)
    v, w = d.act(open_scan(), Pose(0.0, 0.0, 0.0), Pose(3.0, 0.0, 0.0), 0.0)
    assert d.substitutions == 1 and (v, w) != (0.4, 0.0)


def test_driver_shows_the_policy_the_raw_lidar():
    plain, walled = Recorder(), Recorder()
    for policy, wall in ((plain, False), (walled, True)):
        d = local.EdgeDriver(policy)
        d.reset(0.0)
        if wall:
            camera_wall(d)
        d.act(open_scan(), Pose(0.0, 0.0, 0.0), Pose(3.0, 0.0, 0.0), 0.0)
    assert np.array_equal(plain.seen[-1][:N_BEAMS], walled.seen[-1][:N_BEAMS])


def test_driver_reset_empties_the_camera_memory():
    d = local.EdgeDriver(Recorder())
    camera_wall(d)
    d.reset(0.0)
    assert d.camera.virtual_ranges(Pose(0.0, 0.0, 0.0), GEOMETRY).min() == math.inf


def test_driver_registers_a_frame_at_the_pose_of_its_time():
    # A frame taken between two steps goes in at the pose interpolated to its
    # time, not at the pose of the step that reads it.
    from isfr.envs import camera_memory as cm

    d = local.EdgeDriver(Recorder())
    goal = Pose(3.0, 0.0, 0.0)
    d.observe(open_scan(), Pose(0.0, 0.0, 0.0), goal, 0.0)
    depth = np.full((cm.ROWS, cm.COLS), 1.2)
    d.observe(
        open_scan(), Pose(0.04, 0.0, 0.08), goal, 0.096, depth=depth, depth_time=0.048
    )
    want = cm.CameraMemory()
    want.add(cm.depth_to_points(depth), Pose(0.02, 0.0, 0.04), 0.0)
    origin = Pose(0.0, 0.0, 0.0)
    assert np.allclose(d.camera.points(origin), want.points(origin))


def test_driver_adds_a_repeated_frame_once_and_drops_one_older_than_its_poses():
    # The robot returns its last frame until a new one arrives. Added again once
    # it predates the pose history, it would land at a pose that slides along
    # with the robot.
    from isfr.envs import camera_memory as cm

    d = local.EdgeDriver(Recorder())
    goal = Pose(3.0, 0.0, 0.0)
    depth = np.full((cm.ROWS, cm.COLS), 1.2)
    for k in range(13):
        d.observe(
            open_scan(),
            Pose(0.04 * k, 0.0, 0.0),
            goal,
            0.096 * k,
            depth=depth,
            depth_time=0.0,
        )
    want = cm.CameraMemory()
    want.add(cm.depth_to_points(depth), Pose(0.0, 0.0, 0.0), 0.0)
    origin = Pose(0.0, 0.0, 0.0)
    assert len(d.camera) == 1
    held = np.unique(d.camera.points(origin), axis=0)
    assert np.allclose(held, np.unique(want.points(origin), axis=0))
    d.observe(
        open_scan(), Pose(0.52, 0.0, 0.0), goal, 1.248, depth=depth, depth_time=0.1
    )
    assert len(d.camera) == 1


def test_driver_drives_between_two_posts():
    # A doorway's jambs, or a table's legs, 0.8 m apart: go-to treats both as posts.
    class Forward(Recorder):
        def predict(self, obs, deterministic=True):
            return local.velocity_to_action(0.4, 0.0), None

    def posts(a):
        for y in (-0.4, 0.4):
            lx, ly = 0.45, y
            r = math.hypot(lx, ly)
            if abs(math.atan2(ly, lx) - a) < 0.05 / r:
                return r
        return math.inf

    d = local.EdgeDriver(Forward())
    d.reset(0.0)
    v, w = d.act(scan_of(posts), Pose(0.0, 0.0, 0.0), Pose(3.0, 0.0, 0.0), 0.0)
    assert d.substitutions == 0 and np.allclose((v, w), (0.4, 0.0))
