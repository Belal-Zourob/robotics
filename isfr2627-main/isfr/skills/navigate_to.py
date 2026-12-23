"""`navigate-to`: the provided route skill of the D3 spec, section 3.2 (P1.6).

It searches the topological map for the cheapest unblocked route and runs one
`go-to` per edge, with the edge's hint as the goal. When an edge fails it
drives back to the pose where that edge started, marks the edge blocked in
the belief graph, and searches again from the edge's source. It fails with
"no route" when no route remains, and with "lost" when the drive back fails.
`place` is the last place reached, or None once lost. `failures` holds each
failed leg as (edge IRI, the leg's reason), a failed drive back's reason
prefixed "return: ", and each is logged on the `isfr.execution` logger.

`go_to(goal)` builds the skill for one leg, so tests can replace `GoTo`.
Design: docs/specs/2026-10-10-d4-p1.6-execution.md, section 5.5.
"""

from __future__ import annotations

import logging

from rdflib import URIRef

from isfr.knowledge.topology import Hint, compose, invert, route
from isfr.skills.base import Outcome, Skill, Termination

log = logging.getLogger("isfr.execution")


def _pose(robot) -> Hint:
    p = robot.pose()
    return Hint(p["x"], p["y"], p["yaw"])


class NavigateTo(Skill):
    name = "navigate-to"

    def __init__(self, robot, kg, source, target, go_to) -> None:
        self.robot, self.kg = robot, kg
        self.source, self.target = source, target
        self.go_to = go_to
        self.failures: list[tuple[URIRef, str]] = []

    def reset(self) -> None:
        self.place = self.source
        self.route = route(self.kg, self.source, self.target)
        self._child = None
        self._stepped = None
        self._back = False
        self._verdict = None
        self.failures = []
        if self.route is not None:
            self._verdict = self._next()

    def can_start(self, state: dict) -> bool:
        return self.route is not None

    def sense(self) -> dict:
        if self._child is None:
            return {}
        return {"child": self._child, "obs": self._child.sense()}

    def is_done(self, state: dict) -> Termination:
        if self._verdict is not None:
            return self._verdict
        if state.get("child") is not self._child:
            return Termination.RUNNING
        verdict = self._child.is_done(state["obs"])
        if not verdict:
            return Termination.RUNNING
        child, self._child = self._child, None
        child.on_terminate(verdict)
        self._verdict = self._after(verdict)
        return self._verdict or Termination.RUNNING

    def step(self, obs: dict) -> None:
        # A leg started inside is_done has not sensed yet: it neither steps
        # nor waits until the next tick.
        self._stepped = None
        if self._child is not None and obs.get("child") is self._child:
            self._child.step(obs["obs"])
            self._stepped = self._child

    def wait(self) -> None:
        if self._stepped is not None:
            self._stepped.wait()

    def on_terminate(self, verdict: Termination) -> None:
        if self._child is not None:
            child, self._child = self._child, None
            child.on_terminate(verdict)

    def _next(self) -> Termination | None:
        if not self.route:
            return Termination.succeeded()
        self._edge, self.route = self.route[0], self.route[1:]
        self._back = False
        self._origin = _pose(self.robot)
        return self._start(self._edge.hint)

    def _after(self, verdict: Termination) -> Termination | None:
        succeeded = verdict.outcome is Outcome.SUCCESS
        if not succeeded:
            reason = ("return: " if self._back else "") + verdict.reason
            self.failures.append((self._edge.iri, reason))
            log.info("navigate-to: %s failed: %s", self._edge.iri, reason)
        if self._back:
            if not succeeded:
                self.place = None
                return Termination.failed("lost")
            self.kg.block(self._edge.iri)
            self.route = route(self.kg, self._edge.source, self.target)
            if self.route is None:
                return Termination.failed("no route")
            return self._next()
        if succeeded:
            self.place = self._edge.target
            return self._next()
        self._back = True
        return self._start(compose(invert(_pose(self.robot)), self._origin))

    def _start(self, goal: Hint) -> Termination | None:
        child = self.go_to(goal)
        child.reset()
        if child.can_start(child.sense()):
            self._child = child
            return None
        child.on_terminate(Termination.failed("cannot start"))
        return self._after(Termination.failed("cannot start"))
