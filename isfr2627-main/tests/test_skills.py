"""Exercises the D2 contract in isfr.skills.base. Most of it runs against
hand-rolled skills with no robot; the run_to_completion heartbeat test and
the grasp/release tests need a moving clock, so they drive one against
isfr.testing.

isfr.skills.grasp is imported only inside the tests that need it — several
tests above assert it is *not* in sys.modules. That assertion only means
something within this file's own execution order, though: it passes only
because nothing earlier in this process happened to import the module, not
because reading a spec cannot. `_assert_lazy_import` below is the real
guard — a fresh interpreter, so no other test's import can leak in."""

import subprocess
import sys
from pathlib import Path

import pytest

import isfr
from isfr.robot import BridgeError
from isfr.skills.base import Atom, Outcome, Skill, Termination
from isfr.skills.catalogue import default_registry
from isfr.skills.registry import Registry, SkillSpec
from isfr.testing import BASIC_TIME_STEP_MS, GRIPPER_MOTOR_NAME, headless_robot

ISFR_ROOT = Path(isfr.__file__).resolve().parent.parent


def _assert_lazy_import(setup: str, forbidden: str) -> None:
    """Run `setup` in a fresh interpreter and assert `forbidden` was never
    imported as a result — independent of whatever this test file, or an
    earlier test in it, has already imported into *this* process."""
    code = f"import sys\n{setup}\nassert {forbidden!r} not in sys.modules"
    subprocess.run([sys.executable, "-c", code], cwd=ISFR_ROOT, check=True)


class Countdown(Skill):
    """Terminates after `ticks` calls to step(); `outcome` picks how."""

    name = "countdown"

    def __init__(
        self, ticks: int, outcome: Outcome = Outcome.SUCCESS, *, can_start: bool = True
    ):
        self.ticks = ticks
        self.outcome = outcome
        self._can_start = can_start
        self.stepped = 0

    def can_start(self, state):
        return self._can_start

    def sense(self):
        return {"stepped": self.stepped}

    def step(self, obs):
        self.stepped += 1

    def is_done(self, state):
        if state["stepped"] < self.ticks:
            return Termination.RUNNING
        if self.outcome is Outcome.SUCCESS:
            return Termination.succeeded("counted down")
        return Termination.failed("gave up")


class NeverDone(Skill):
    name = "never-done"

    def can_start(self, state):
        return True

    def step(self, obs):
        pass

    def is_done(self, state):
        return Termination.RUNNING


class Rerunnable(Skill):
    """Succeeds after `n` steps; clears its counter on reset()."""

    name = "rerunnable"

    def __init__(self, n: int, *, can_start: bool = True):
        self.n = n
        self._can_start = can_start
        self.reset()

    def reset(self):
        self.stepped = 0

    def can_start(self, state):
        return self._can_start

    def step(self, obs):
        self.stepped += 1

    def is_done(self, state):
        if self.stepped >= self.n:
            return Termination.succeeded("done")
        return Termination.RUNNING


def test_success_termination():
    verdict = Countdown(3).run_to_completion()
    assert verdict
    assert verdict.outcome is Outcome.SUCCESS
    assert verdict.reason == "counted down"


def test_failure_termination():
    verdict = Countdown(3, Outcome.FAILURE).run_to_completion()
    assert verdict
    assert verdict.outcome is Outcome.FAILURE
    assert verdict.reason == "gave up"


def test_initiation_set_not_satisfied():
    skill = Countdown(3, can_start=False)
    verdict = skill.run_to_completion()
    assert verdict.outcome is Outcome.FAILURE
    assert verdict.reason == "initiation set not satisfied"
    assert skill.stepped == 0


def test_tick_budget_exhausted():
    verdict = NeverDone().run_to_completion(max_ticks=10)
    assert verdict.outcome is Outcome.FAILURE
    assert verdict.reason == "exceeded 10 ticks"


def test_the_four_terminations_are_distinguishable():
    verdicts = [
        Countdown(1).run_to_completion(),
        Countdown(1, Outcome.FAILURE).run_to_completion(),
        Countdown(1, can_start=False).run_to_completion(),
        NeverDone().run_to_completion(max_ticks=5),
    ]
    reasons = {v.reason for v in verdicts}
    assert len(reasons) == 4
    assert [v.outcome for v in verdicts] == [
        Outcome.SUCCESS,
        Outcome.FAILURE,
        Outcome.FAILURE,
        Outcome.FAILURE,
    ]


def test_running_is_falsy_terminal_is_truthy():
    assert not Termination.RUNNING
    assert Termination.succeeded()
    assert Termination.failed("x")


def test_step_count_matches_countdown():
    skill = Countdown(4)
    skill.run_to_completion()
    assert skill.stepped == 4


def test_run_to_completion_calls_wait_once_per_tick():
    class Waiter(Countdown):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.waits = 0

        def wait(self):
            self.waits += 1

    skill = Waiter(4)
    skill.run_to_completion()
    assert skill.waits == skill.stepped == 4


def test_run_to_completion_resets_state_so_an_instance_is_reusable():
    skill = Rerunnable(3)
    first = skill.run_to_completion()
    second = skill.run_to_completion()
    assert first.outcome is Outcome.SUCCESS
    assert second.outcome is Outcome.SUCCESS
    assert skill.stepped == 3


def test_on_terminate_fires_with_the_final_verdict_on_every_path():
    class Watched(Rerunnable):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.terminations = []

        def on_terminate(self, verdict):
            self.terminations.append(verdict)

    succeeded = Watched(3)
    succeeded.run_to_completion()
    cannot_start = Watched(3, can_start=False)
    cannot_start.run_to_completion()
    times_out = Watched(3)
    times_out.run_to_completion(max_ticks=1)

    assert [v.outcome for v in succeeded.terminations] == [Outcome.SUCCESS]
    assert [v.reason for v in succeeded.terminations] == ["done"]
    assert [v.outcome for v in cannot_start.terminations] == [Outcome.FAILURE]
    assert [v.reason for v in cannot_start.terminations] == [
        "initiation set not satisfied"
    ]
    assert [v.outcome for v in times_out.terminations] == [Outcome.FAILURE]
    assert [v.reason for v in times_out.terminations] == ["exceeded 1 ticks"]


def test_on_terminate_runs_even_when_step_raises():
    class Explodes(Rerunnable):
        def __init__(self):
            super().__init__(3)
            self.terminated_with = None

        def step(self, obs):
            raise RuntimeError("boom")

        def on_terminate(self, verdict):
            self.terminated_with = verdict

    skill = Explodes()
    with pytest.raises(RuntimeError, match="boom"):
        skill.run_to_completion()
    assert skill.terminated_with is Termination.RUNNING


def test_on_terminate_failing_on_a_clean_exit_propagates():
    # A cleanup failure with no exception already in flight is a real
    # fault: run_to_completion must not swallow it.
    class BadCleanup(Rerunnable):
        def on_terminate(self, verdict):
            raise RuntimeError("cleanup failed")

    with pytest.raises(RuntimeError, match="cleanup failed"):
        BadCleanup(3).run_to_completion()


def test_on_terminate_failing_during_an_exception_does_not_mask_it():
    # step() already raised; on_terminate's own failure must not replace
    # that original exception.
    class BadCleanup(Rerunnable):
        def step(self, obs):
            raise RuntimeError("original")

        def on_terminate(self, verdict):
            raise RuntimeError("cleanup also failed")

    with pytest.raises(RuntimeError, match="^original$"):
        BadCleanup(3).run_to_completion()


class SampleCounter(Skill):
    """Robot-backed: succeeds after `ticks` heartbeats. wait() blocks on the
    simulator, so run_to_completion cannot finish faster than sim time."""

    name = "sample-counter"

    def __init__(self, robot, ticks):
        self.robot = robot
        self.ticks = ticks
        self.seen = 0

    def can_start(self, state):
        return True

    def step(self, obs):
        pass

    def wait(self):
        self.robot.wait_for_sample()
        self.seen += 1

    def is_done(self, state):
        if self.seen >= self.ticks:
            return Termination.succeeded("counted the ticks")
        return Termination.RUNNING


def test_run_to_completion_advances_simulation_time_in_sync_mode():
    # Sync mode is the deterministic case: the clock only moves when wait()
    # steps it. A skill that never overrode wait() would spin the budget
    # against a frozen clock and fail here.
    with headless_robot() as (_, robot):
        robot.sync(True)
        start = robot.time()
        verdict = SampleCounter(robot, 5).run_to_completion(max_ticks=50)
        assert verdict.outcome is Outcome.SUCCESS
        assert robot.time() - start >= 5 * BASIC_TIME_STEP_MS / 1000


def test_atom_renders_pddl():
    assert str(Atom("holding", ("?obj",))) == "(holding ?obj)"
    assert str(Atom("holding", ("?obj",), negated=True)) == "(not (holding ?obj))"
    assert str(Atom("gripper-empty")) == "(gripper-empty)"


def test_atom_is_hashable_and_comparable():
    assert Atom("at", ("?a", "?b")) == Atom("at", ("?a", "?b"))
    assert len({Atom("at", ("?a",)), Atom("at", ("?a",))}) == 1


NAVIGATE = SkillSpec(
    name="go-to",
    parameters=("from", "to"),
    preconditions=(Atom("at", ("?from",)), Atom("connected", ("?from", "?to"))),
    effects=(Atom("at", ("?to",)), Atom("at", ("?from",), negated=True)),
    learned=True,
    implementation=None,
    summary="drive the base from one place to a connected one",
)

TAP = SkillSpec(
    name="tap",
    implementation="tests.skill_fixtures:Tap",
    summary="a test skill in its own module",
)


def test_reads_preconditions_and_effects_without_loading_the_implementation():
    assert "tests.skill_fixtures" not in sys.modules
    reg = Registry()
    reg.register(NAVIGATE)
    reg.register(TAP)
    spec = reg.spec("go-to")
    assert [str(a) for a in spec.preconditions] == [
        "(at ?from)",
        "(connected ?from ?to)",
    ]
    assert [str(a) for a in spec.effects] == ["(at ?to)", "(not (at ?from))"]
    assert reg.spec("tap").summary == "a test skill in its own module"
    assert "tests.skill_fixtures" not in sys.modules


def test_registry_reading_a_spec_imports_no_implementation_module():
    _assert_lazy_import(
        "from isfr.skills.registry import Registry, SkillSpec\n"
        "reg = Registry()\n"
        "reg.register(SkillSpec(name='tap', implementation='tests.skill_fixtures:Tap'))\n"
        "reg.spec('tap')\n",
        "tests.skill_fixtures",
    )


def test_load_resolves_implementation_only_when_called():
    reg = Registry()
    reg.register(TAP)
    cls = reg.load("tap")
    assert "tests.skill_fixtures" in sys.modules
    assert issubclass(cls, Skill)
    assert cls.name == "tap"


def test_load_on_unbuilt_skill_raises_with_name():
    reg = Registry()
    reg.register(NAVIGATE)
    with pytest.raises(NotImplementedError, match="go-to"):
        reg.load("go-to")


def test_duplicate_register_raises():
    reg = Registry()
    reg.register(NAVIGATE)
    with pytest.raises(ValueError, match="go-to"):
        reg.register(NAVIGATE)


def test_spec_on_an_unknown_name_lists_the_known_ones():
    reg = Registry()
    reg.register(NAVIGATE)
    reg.register(TAP)
    with pytest.raises(KeyError, match=r"no skill 'nope'.*go-to.*tap"):
        reg.spec("nope")


def test_load_on_an_unknown_name_raises_the_same_as_spec():
    reg = Registry()
    with pytest.raises(KeyError, match="no skill 'nope'"):
        reg.load("nope")


def test_load_on_a_malformed_implementation_string_raises_value_error():
    reg = Registry()
    reg.register(SkillSpec(name="broken", implementation="tests.skill_fixtures"))
    with pytest.raises(ValueError, match="malformed implementation string"):
        reg.load("broken")


def test_load_on_a_non_skill_implementation_raises_type_error():
    reg = Registry()
    reg.register(
        SkillSpec(name="broken", implementation="tests.skill_fixtures:NotASkill")
    )
    with pytest.raises(TypeError, match="not a Skill subclass"):
        reg.load("broken")


def test_registry_container_protocol():
    reg = Registry()
    reg.register(NAVIGATE)
    reg.register(TAP)
    assert "go-to" in reg
    assert len(reg) == 2
    assert sorted(reg.names()) == ["go-to", "tap"]
    assert {s.name for s in reg} == {"go-to", "tap"}


def test_default_registry_lists_the_nine_builtin_skills():
    reg = default_registry()
    assert sorted(reg.names()) == [
        "detect",
        "go-to",
        "grasp",
        "hand-over",
        "ik-solve",
        "navigate-to",
        "place-base-for",
        "reach-to",
        "release",
    ]


def test_default_registry_is_a_fresh_instance_each_call():
    assert default_registry() is not default_registry()


def test_only_the_route_level_and_symbolic_skills_are_plannable():
    # go-to traverses one edge and stays out of the domain (D3 spec, 3.4);
    # ik-solve and detect change no state worth planning (week 6 spec, 5.2).
    reg = default_registry()
    assert {s.name for s in reg if not s.plannable} == {"go-to", "ik-solve", "detect"}
    assert SkillSpec(name="tap").plannable


def test_builtin_preconditions_and_effects_are_readable_as_data():
    reg = default_registry()
    grasp = reg.spec("grasp")
    assert [str(a) for a in grasp.preconditions] == [
        "(gripper-at ?obj)",
        "(arm-placed)",
        "(gripper-empty)",
        "(at ?place)",
        "(object-at ?obj ?place)",
    ]
    assert [str(a) for a in grasp.effects] == [
        "(holding ?obj)",
        "(not (gripper-empty))",
        "(not (gripper-at ?obj))",
        "(not (base-placed-for ?obj))",
        "(not (object-at ?obj ?place))",
    ]
    assert grasp.parameters == ("obj", "place")
    assert reg.spec("go-to").learned is True
    assert reg.spec("grasp").learned is False
    assert "isfr.skills.grasp" not in sys.modules


def test_every_builtin_variable_is_a_declared_parameter():
    # PDDL binds only an action's parameters. A variable used in a
    # precondition or effect but not declared is unbound, and the D3 spec's
    # meta-action validator (section 4.2) rejects the same defect.
    for spec in default_registry():
        declared = {f"?{p}" for p in spec.parameters}
        used = {
            arg
            for atom in (*spec.preconditions, *spec.effects)
            for arg in atom.args
            if arg.startswith("?")
        }
        assert used <= declared, (
            f"{spec.name} uses {sorted(used - declared)} without declaring them"
        )


def test_navigate_to_and_hand_over_are_provided_skills():
    reg = default_registry()
    navigate_to = reg.spec("navigate-to")
    assert navigate_to.learned is False
    assert navigate_to.parameters == ("from", "to")
    assert [str(a) for a in navigate_to.preconditions] == [
        "(at ?from)",
        "(reachable ?from ?to)",
    ]
    assert [str(a) for a in navigate_to.effects] == [
        "(at ?to)",
        "(not (at ?from))",
        "(not (base-placed))",
        "(not (arm-placed))",
    ]
    hand_over = reg.spec("hand-over")
    assert hand_over.learned is False
    assert hand_over.parameters == ("obj", "person", "place")
    assert [str(a) for a in hand_over.preconditions] == [
        "(holding ?obj)",
        "(at ?place)",
        "(person-at ?person ?place)",
    ]
    assert [str(a) for a in hand_over.effects] == [
        "(has ?person ?obj)",
        "(gripper-empty)",
        "(not (holding ?obj))",
    ]


def test_default_registry_reading_specs_imports_no_concrete_skill_module():
    _assert_lazy_import(
        "from isfr.skills.catalogue import default_registry\n"
        "reg = default_registry()\n"
        "[reg.spec(n) for n in reg.names()]\n",
        "isfr.skills.grasp",
    )


def test_unbuilt_builtins_raise_on_load():
    reg = default_registry()
    for name in (
        "place-base-for",
        "reach-to",
        "hand-over",
        "ik-solve",
        "detect",
    ):
        with pytest.raises(NotImplementedError, match=name):
            reg.load(name)


def test_navigate_to_loads():
    from isfr.skills.navigate_to import NavigateTo

    assert default_registry().load("navigate-to") is NavigateTo


def test_provided_skills_carry_an_implementation_string():
    reg = default_registry()
    assert reg.spec("grasp").implementation == "isfr.skills.grasp:Grasp"
    assert reg.spec("release").implementation == "isfr.skills.grasp:Release"
    assert reg.spec("go-to").implementation == "isfr.skills.go_to:GoTo"


# --- the grasp / release reference skills (T4's done-condition: load() works)


@pytest.fixture(params=[False, True], ids=["free", "sync"])
def gripper_robot(request):
    with headless_robot() as (bridge, robot):
        if request.param:
            robot.sync(True)
        yield bridge, robot


def _finger_velocity(robot):
    # In sync mode nothing publishes a fresh sample between the skill's last
    # wait() and on_terminate()'s gripper_stop() — the stop is acknowledged
    # but not yet reflected in sensor/joints until the next step. Force one.
    robot.wait_for_sample()
    return robot.joints()["commanded_velocity"].get(GRIPPER_MOTOR_NAME, 0.0)


def test_grasp_and_release_resolve_from_the_registry():
    from isfr.skills.grasp import Grasp, Release

    reg = default_registry()
    assert reg.load("grasp") is Grasp
    assert reg.load("release") is Release


def test_gripper_skill_raises_on_a_motor_with_no_position_range(
    gripper_robot, monkeypatch
):
    # Webots reports min_position == max_position == 0 for an unbounded
    # joint. Silently accepting that collapses every threshold to zero and
    # reads as a wrong-but-plausible "initiation set not satisfied".
    _, robot = gripper_robot
    monkeypatch.setattr(robot, "gripper_limits", lambda: (0.0, 0.0))
    with pytest.raises(BridgeError, match="no position range"):
        default_registry().load("grasp")(robot)


def test_grasp_succeeds_when_an_object_stalls_the_finger(gripper_robot):
    bridge, robot = gripper_robot
    bridge.grasp_obstruction = 0.4  # an object mid-travel
    verdict = default_registry().load("grasp")(robot).run_to_completion()
    assert verdict.outcome is Outcome.SUCCESS
    assert verdict.reason == "holding the object"
    assert _finger_velocity(robot) == pytest.approx(0.0)  # motor no longer straining


def test_grasp_fails_when_it_closes_on_nothing(gripper_robot):
    _, robot = gripper_robot
    verdict = default_registry().load("grasp")(robot).run_to_completion()
    assert verdict.outcome is Outcome.FAILURE
    assert verdict.reason == "gripper closed on nothing"
    assert _finger_velocity(robot) == pytest.approx(0.0)


def test_grasp_succeeds_on_a_wide_object(gripper_robot):
    # Below the old distance-based _MIN_TRAVEL cutoff (0.1 * travel), clear
    # of _LIMIT_BAND * travel (0.05) so it doesn't read as "closed" either.
    # Regression for finding 3: a wide object used to be misread as a stall
    # before the finger ever left its start position.
    bridge, robot = gripper_robot
    bridge.grasp_obstruction = 0.12
    verdict = default_registry().load("grasp")(robot).run_to_completion()
    assert verdict.outcome is Outcome.SUCCESS
    assert verdict.reason == "holding the object"


def test_grasp_stops_the_motor_on_the_run_to_completion_budget_path(gripper_robot):
    # Regression for finding 1: run_to_completion's own budget used to exit
    # without ever reaching gripper_stop().
    bridge, robot = gripper_robot
    bridge.grasp_obstruction = 0.4  # the skill's own 200-tick budget never fires
    verdict = default_registry().load("grasp")(robot).run_to_completion(max_ticks=15)
    assert verdict.outcome is Outcome.FAILURE
    assert verdict.reason == "exceeded 15 ticks"
    assert _finger_velocity(robot) == pytest.approx(0.0)


def test_grasp_stops_the_motor_on_its_own_budget_path(gripper_robot):
    _, robot = gripper_robot
    verdict = default_registry().load("grasp")(robot, max_ticks=10).run_to_completion()
    assert verdict.outcome is Outcome.FAILURE
    assert verdict.reason == "grasp did not settle within 10 ticks"
    assert _finger_velocity(robot) == pytest.approx(0.0)


def test_a_grasp_instance_is_reusable(gripper_robot):
    # Regression for finding 2: a second run on the same instance used to
    # never re-issue _drive(), so it "succeeded" instantly on stale state.
    bridge, robot = gripper_robot
    skill = default_registry().load("grasp")(robot)

    first = skill.run_to_completion()
    assert first.outcome is Outcome.FAILURE
    assert first.reason == "gripper closed on nothing"

    robot.gripper_open()
    robot.sleep(2.5)
    bridge.grasp_obstruction = 0.4
    second = skill.run_to_completion()
    assert second.outcome is Outcome.SUCCESS
    assert second.reason == "holding the object"


def test_is_done_is_a_pure_query(gripper_robot):
    _, robot = gripper_robot
    skill = default_registry().load("grasp")(robot)
    for _ in range(3):
        skill.step(skill.sense())
    ticks_before = skill._ticks
    velocity_before = _finger_velocity(robot)
    for _ in range(3):
        skill.is_done(skill.sense())
    assert skill._ticks == ticks_before
    assert _finger_velocity(robot) == velocity_before


def test_on_terminate_failure_propagates_on_a_normal_return(gripper_robot, monkeypatch):
    # A gripper_stop() failure on a clean exit is a real fault -- the motor
    # did not get stopped -- and must surface rather than be swallowed on
    # the guess that the bridge is already gone. Regression: on_terminate
    # used to catch BridgeError unconditionally, so this used to report
    # SUCCESS/FAILURE with the finger still driving.
    _, robot = gripper_robot
    skill = default_registry().load("grasp")(robot, max_ticks=3)
    monkeypatch.setattr(
        robot, "gripper_stop", lambda: (_ for _ in ()).throw(BridgeError("transient"))
    )
    with pytest.raises(BridgeError, match="transient"):
        skill.run_to_completion()


def test_on_terminate_never_masks_an_exception_already_propagating(
    gripper_robot, monkeypatch
):
    # sense() raising is the "bridge is plausibly dead" case: on_terminate's
    # own cleanup failure must not replace the original exception.
    _, robot = gripper_robot
    skill = default_registry().load("grasp")(robot, max_ticks=3)
    monkeypatch.setattr(
        robot,
        "gripper_position",
        lambda *a, **k: (_ for _ in ()).throw(BridgeError("bridge dead")),
    )
    monkeypatch.setattr(
        robot,
        "gripper_stop",
        lambda: (_ for _ in ()).throw(BridgeError("cleanup also failed")),
    )
    with pytest.raises(BridgeError, match="bridge dead"):
        skill.run_to_completion()


def test_the_two_grasp_terminations_are_distinguishable_by_the_caller():
    def run(obstruction):
        with headless_robot(grasp_obstruction=obstruction) as (_, robot):
            return default_registry().load("grasp")(robot).run_to_completion()

    held, empty = run(0.4), run(None)
    assert (held.outcome, empty.outcome) == (Outcome.SUCCESS, Outcome.FAILURE)
    assert held.reason != empty.reason


def test_release_opens_the_finger_after_a_grasp(gripper_robot):
    bridge, robot = gripper_robot
    bridge.grasp_obstruction = 0.4
    default_registry().load("grasp")(robot).run_to_completion()
    bridge.grasp_obstruction = None  # the object is gone once released
    verdict = default_registry().load("release")(robot).run_to_completion()
    assert verdict.outcome is Outcome.SUCCESS
    assert verdict.reason == "gripper open"


def test_release_needs_something_held_to_start(gripper_robot):
    _, robot = gripper_robot  # finger starts open
    verdict = default_registry().load("release")(robot).run_to_completion()
    assert verdict.outcome is Outcome.FAILURE
    assert verdict.reason == "initiation set not satisfied"


def test_release_fails_when_the_finger_stalls_before_open(gripper_robot):
    # release_obstruction is grasp_obstruction's opening mirror: something
    # (a snagged object, a jammed finger) stops the release short of the
    # open limit, distinct from either "open" or "still closed".
    bridge, robot = gripper_robot
    bridge.grasp_obstruction = 0.4
    default_registry().load("grasp")(robot).run_to_completion()
    bridge.grasp_obstruction = None
    bridge.release_obstruction = 0.2
    verdict = default_registry().load("release")(robot).run_to_completion()
    assert verdict.outcome is Outcome.FAILURE
    assert verdict.reason == "finger stalled before the open limit"


def test_release_fails_when_it_never_leaves_the_closed_limit(gripper_robot):
    # The motor never responds to the open command: the finger stalls right
    # where it started, near the closed limit.
    bridge, robot = gripper_robot
    default_registry().load("grasp")(robot).run_to_completion()  # closes on nothing
    bridge.release_obstruction = 0.78  # within _LIMIT_BAND of GRIPPER_CLOSED_POSITION
    verdict = default_registry().load("release")(robot).run_to_completion()
    assert verdict.outcome is Outcome.FAILURE
    assert verdict.reason == "gripper did not open"


def test_grasp_module_holds_no_device_name_or_joint_limit():
    import inspect

    import isfr.skills.grasp

    src = inspect.getsource(isfr.skills.grasp)
    assert "finger joint" not in src  # the GRIPPER_FINGER_SUBSTRING value
    assert "front::" not in src
