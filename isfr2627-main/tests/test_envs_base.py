"""The simulator-independent half of base placement (P1.3a, R1-R4)."""

import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

import isfr
from isfr.envs.base import (
    N_BEAMS,
    SCAN_FOV,
    PlacementEnv,
    Pose,
    SceneInfo,
    TableBox,
    Verdict,
    action_to_pose,
    resample_scan,
    sample_placement,
    slide_in,
    standoff,
    travel,
    wrap,
)
from tests.env_fixtures import OBJECT_ONLY_SPACE, object_only, placement_env


def synthetic_scan(n, fov=SCAN_FOV, fill=math.inf):
    return {
        "ranges": [fill] * n,
        "angle_min": -fov / 2,
        "angle_max": fov / 2,
        "angle_increment": fov / (n - 1),
        "range_min": 0.2,
        "range_max": 5.6,
    }


def index_of(scan, angle):
    return round((angle - scan["angle_min"]) / scan["angle_increment"])


def test_import_isfr_envs_is_light():
    code = (
        "import sys, isfr.envs, isfr.envs.base;"
        "print(sorted(m for m in ('mujoco', 'torch', 'zmq') if m in sys.modules))"
    )
    cwd = Path(isfr.__file__).resolve().parents[1]
    out = subprocess.run(
        [sys.executable, "-c", code],
        capture_output=True,
        text=True,
        check=True,
        cwd=cwd,
    )
    assert out.stdout.strip() == "[]"


def test_pose_compose_and_inverse_round_trip():
    a = Pose(1.0, 2.0, 0.7)
    b = Pose(-0.5, 0.3, -2.0)
    c = a.compose(b)
    back = a.inverse().compose(c)
    assert back.x == pytest.approx(b.x) and back.y == pytest.approx(b.y)
    assert wrap(back.yaw - b.yaw) == pytest.approx(0.0, abs=1e-12)
    p = a.apply([1.0, 0.0, 0.8])
    assert p == pytest.approx([1.0 + math.cos(0.7), 2.0 + math.sin(0.7), 0.8])


def test_resample_on_a_sparse_scan_marks_only_hit_bins():
    beams = resample_scan(synthetic_scan(8, fill=1.0))
    assert int(np.isclose(beams, 1.0).sum()) == 8
    assert int(np.isinf(beams).sum()) == N_BEAMS - 8


def test_resample_takes_the_nearest_return_per_bin_and_reads_null_as_no_return():
    scan = synthetic_scan(667)
    i = index_of(scan, math.radians(50))
    scan["ranges"][i] = 1.0
    scan["ranges"][i + 1] = 0.8
    scan["ranges"][0] = None
    beams = resample_scan(scan)
    assert beams.shape == (N_BEAMS,)
    assert int(np.argmin(beams)) == 45
    assert beams[45] == pytest.approx(0.8)


def test_narrow_scan_is_rejected():
    with pytest.raises(ValueError):
        resample_scan(synthetic_scan(100, fov=3.0))


def test_resample_treats_self_hits_as_no_return():
    scan = synthetic_scan(667)
    scan["ranges"][index_of(scan, math.radians(110))] = 0.25
    scan["ranges"][index_of(scan, math.radians(-110))] = 0.25
    scan["ranges"][index_of(scan, math.radians(50))] = 1.0
    beams = resample_scan(scan)
    assert np.isinf(beams[61]) and np.isinf(beams[2])
    assert beams[45] == pytest.approx(1.0)


def test_resample_keeps_close_returns_outside_the_self_hit_sectors():
    """A return under SELF_HIT_RANGE ahead is an obstacle about to be hit, and
    reading it as free space hid it from a navigation policy (P1.3c)."""
    scan = synthetic_scan(667)
    scan["ranges"][index_of(scan, 0.0)] = 0.25
    scan["ranges"][index_of(scan, math.radians(-80))] = 0.25
    beams = resample_scan(scan)
    assert beams[N_BEAMS // 2] == pytest.approx(0.25)
    side = math.floor((math.radians(-80) + SCAN_FOV / 2) / SCAN_FOV * N_BEAMS)
    assert beams[side] == pytest.approx(0.25)


def test_action_to_pose_maps_the_box_corners():
    obj = np.array([2.0, 1.0, 0.8])
    near_front = action_to_pose([-1.0, 0.0, 0.0], obj)
    assert (near_front.x, near_front.y) == pytest.approx((2.3, 1.0))
    assert wrap(near_front.yaw - math.pi) == pytest.approx(0.0, abs=1e-12)
    far_left = action_to_pose([1.0, 0.5, 1.0], obj)
    assert (far_left.x, far_left.y) == pytest.approx((2.0, 2.2))
    assert wrap(far_left.yaw - (-math.pi / 2 + math.pi / 4)) == pytest.approx(
        0.0, abs=1e-12
    )
    clipped = action_to_pose([5.0, 0.0, 0.0], obj)
    assert (clipped.x, clipped.y) == pytest.approx((3.2, 1.0))


class StubBackend:
    """Succeeds when the base is sent within 0.8 m of the object."""

    def __init__(self):
        self.obj = np.array([1.5, 0.0, 0.8])
        self.sent = []

    def new_scene(self):
        return SceneInfo(self.obj.copy(), TableBox(1.8, 0.0, 0.0, 0.6, 0.8, 0.74))

    def scan(self):
        return synthetic_scan(667, fill=2.0)

    def execute(self, pose):
        self.sent.append(pose)
        d = math.hypot(pose.x - self.obj[0], pose.y - self.obj[1])
        return Verdict(d < 0.8, False, max(0.0, d - 0.8), pose)

    check = execute


def test_env_is_one_step_and_reports_success():
    backend = StubBackend()
    env = placement_env(backend)
    obs, _ = env.reset(seed=0)
    assert obs.shape == (3,) and obs == pytest.approx(backend.obj)
    _, r, terminated, truncated, info = env.step(np.array([-1.0, 1.0, 0.0], np.float32))
    assert terminated and not truncated
    assert r == 1.0 and info["is_success"] and isinstance(info["verdict"], Verdict)
    assert backend.sent[0].x == pytest.approx(1.2)


def test_env_noise_is_reproducible_under_a_seed():
    env = placement_env(StubBackend(), obj_noise=0.02, range_noise=0.01)
    a, _ = env.reset(seed=3)
    b, _ = env.reset(seed=3)
    assert np.array_equal(a, b)
    assert not np.allclose(a[:3], [1.5, 0.0, 0.8], atol=1e-6)


def test_env_passes_the_noisy_object_and_the_table_to_observe():
    seen = []

    def observe(scan, scene):
        seen.append((scan, scene))
        return object_only(scan, scene)

    backend = StubBackend()
    env = PlacementEnv(
        backend, observe, lambda v: 0.0, OBJECT_ONLY_SPACE, obj_noise=0.05
    )
    env.reset(seed=1)
    scan, scene = seen[0]
    assert len(scan["ranges"]) == 667
    assert scene.table == backend.new_scene().table
    assert not np.allclose(scene.obj, backend.obj)


def test_sample_placement_returns_the_first_success():
    rng = np.random.default_rng(0)
    backend = StubBackend()
    pose, tries = sample_placement(backend, backend.obj, rng, n=64)
    assert pose is not None and 1 <= tries <= 64
    assert math.hypot(pose.x - 1.5, pose.y) < 0.8


def test_travel_is_the_distance_and_both_turns():
    assert travel(Pose(1.0, 0.0, 0.0)) == pytest.approx((1.0, 0.0))
    assert travel(Pose(1.0, 1.0, math.pi / 4)) == pytest.approx(
        (math.sqrt(2), math.pi / 4)
    )
    assert travel(Pose(0.0, 1.0, 0.0)) == pytest.approx((1.0, math.pi))
    assert travel(Pose(0.0, 0.0, -0.5)) == pytest.approx((0.0, 0.5))


def test_sample_placement_nearest_tries_all_and_travels_least():
    backend = StubBackend()
    first, _ = sample_placement(backend, backend.obj, np.random.default_rng(0))
    backend.sent.clear()
    nearest, tries = sample_placement(
        backend, backend.obj, np.random.default_rng(0), nearest=True
    )
    assert tries == len(backend.sent) == 64
    assert backend.execute(nearest).success
    accepted = [p for p in backend.sent[:64] if backend.execute(p).success]
    assert sum(travel(nearest)) == min(sum(travel(p)) for p in accepted)
    assert sum(travel(nearest)) <= sum(travel(first))


class BandBackend:
    """Reaches from 0.5 to 0.8 m from the object, and is 10 cm clear of
    everything only beyond 0.6 m."""

    def __init__(self):
        self.obj = np.array([1.5, 0.0, 0.8])
        self.checked = []

    def check(self, pose):
        self.checked.append(pose)
        d = standoff(pose, self.obj)
        clearance = 0.05 if d < 0.6 else 0.3
        return Verdict(
            0.5 <= d < 0.8, False, 0.0, pose, standoff=d, clearance=clearance
        )


def test_slide_in_keeps_the_bearing_and_heading_and_a_band_inside():
    backend = BandBackend()
    proposed = action_to_pose([0.5, 0.25, 0.4], backend.obj)
    pose, checks = slide_in(backend, proposed, backend.obj)
    # 0.60 is the first clear stand-off; 0.60 to 0.70 must all pass.
    assert standoff(pose, backend.obj) == pytest.approx(0.7)
    assert checks == len(backend.checked) == 9
    bearing = lambda p: math.atan2(p.y - backend.obj[1], p.x - backend.obj[0])
    assert bearing(pose) == pytest.approx(bearing(proposed))
    assert pose.yaw == pytest.approx(proposed.yaw)


def test_slide_in_without_a_band_stops_at_the_first_clear_pose():
    backend = BandBackend()
    proposed = action_to_pose([0.5, 0.25, 0.4], backend.obj)
    pose, _ = slide_in(backend, proposed, backend.obj, inner=0.0)
    assert standoff(pose, backend.obj) == pytest.approx(0.6)


def test_slide_in_returns_the_proposal_when_nothing_nearer_passes():
    backend = BandBackend()
    proposed = action_to_pose([-0.6, -0.5, 0.0], backend.obj)
    assert standoff(proposed, backend.obj) == pytest.approx(0.48)
    pose, checks = slide_in(backend, proposed, backend.obj)
    assert pose == proposed and checks == 4
