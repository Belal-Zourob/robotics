"""The built-in skill catalogue: the P1.2 table as pure data.

These predicate names are used verbatim by the planning layer (P1.5) and by
the week 6 check.py, so renaming one changes both.
The learned/provided split, though, is settled (D2, PLAN.md): navigation,
base placement, and collision-free reaching are learned; IK, grasping, and
detection are provided. `plannable` marks what the PDDL domain holds: go-to
is the one-edge skill that navigate-to runs, and ik-solve and detect change
no symbolic state (week 6 spec, section 5.2).

No import side effects and no module-level singleton: `default_registry()`
builds a fresh `Registry` each call.
"""

from __future__ import annotations

from isfr.skills.base import Atom
from isfr.skills.registry import Registry, SkillSpec

BUILTIN_SKILLS: tuple[SkillSpec, ...] = (
    SkillSpec(
        name="go-to",
        parameters=("from", "to"),
        preconditions=(Atom("at", ("?from",)), Atom("connected", ("?from", "?to"))),
        effects=(Atom("at", ("?to",)), Atom("at", ("?from",), negated=True)),
        learned=True,
        implementation="isfr.skills.go_to:GoTo",
        plannable=False,
        summary="drive the base along one topological edge, handling obstacles the map does not know",
    ),
    SkillSpec(
        name="navigate-to",
        parameters=("from", "to"),
        preconditions=(Atom("at", ("?from",)), Atom("reachable", ("?from", "?to"))),
        effects=(
            Atom("at", ("?to",)),
            Atom("at", ("?from",), negated=True),
            Atom("base-placed", negated=True),
            Atom("arm-placed", negated=True),
        ),
        learned=False,
        implementation="isfr.skills.navigate_to:NavigateTo",
        summary="follow a uniform-cost route through the topological map, one go-to per edge (D3)",
    ),
    SkillSpec(
        name="place-base-for",
        parameters=("obj", "place"),
        preconditions=(Atom("at", ("?place",)), Atom("object-at", ("?obj", "?place"))),
        effects=(Atom("base-placed-for", ("?obj",)), Atom("base-placed")),
        learned=True,
        implementation=None,
        summary="move the base to a pose from which the object is reachable",
    ),
    SkillSpec(
        name="reach-to",
        parameters=("obj",),
        preconditions=(
            Atom("base-placed-for", ("?obj",)),
            Atom("base-placed"),
            Atom("gripper-empty"),
        ),
        effects=(Atom("gripper-at", ("?obj",)), Atom("arm-placed")),
        learned=True,
        implementation=None,
        summary="collision-free arm motion to a goal configuration from IK",
    ),
    SkillSpec(
        name="ik-solve",
        parameters=("pose",),
        learned=False,
        implementation=None,
        plannable=False,
        summary="classical inverse kinematics; a computation, registered so the planner can see it",
    ),
    SkillSpec(
        name="grasp",
        parameters=("obj", "place"),
        preconditions=(
            Atom("gripper-at", ("?obj",)),
            Atom("arm-placed"),
            Atom("gripper-empty"),
            Atom("at", ("?place",)),
            Atom("object-at", ("?obj", "?place")),
        ),
        effects=(
            Atom("holding", ("?obj",)),
            Atom("gripper-empty", negated=True),
            Atom("gripper-at", ("?obj",), negated=True),
            Atom("base-placed-for", ("?obj",), negated=True),
            Atom("object-at", ("?obj", "?place"), negated=True),
        ),
        learned=False,
        implementation="isfr.skills.grasp:Grasp",
        summary="close the gripper until the fingers stall on the object",
    ),
    SkillSpec(
        name="release",
        parameters=("obj",),
        preconditions=(Atom("holding", ("?obj",)),),
        effects=(Atom("gripper-empty"), Atom("holding", ("?obj",), negated=True)),
        learned=False,
        implementation="isfr.skills.grasp:Release",
        summary="open the gripper until the fingers reach the open stop",
    ),
    SkillSpec(
        name="hand-over",
        parameters=("obj", "person", "place"),
        preconditions=(
            Atom("holding", ("?obj",)),
            Atom("at", ("?place",)),
            Atom("person-at", ("?person", "?place")),
        ),
        effects=(
            Atom("has", ("?person", "?obj")),
            Atom("gripper-empty"),
            Atom("holding", ("?obj",), negated=True),
        ),
        learned=False,
        implementation=None,
        summary="offer the held object to a person confirmed at this place, then release it",
    ),
    SkillSpec(
        name="detect",
        parameters=("obj",),
        effects=(Atom("detected", ("?obj",)),),
        learned=False,
        implementation=None,
        plannable=False,
        summary="YOLO wrapper grounding object symbols in camera frames (P1.7)",
    ),
)


def default_registry() -> Registry:
    registry = Registry()
    for spec in BUILTIN_SKILLS:
        registry.register(spec)
    return registry
