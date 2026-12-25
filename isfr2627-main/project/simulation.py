"""A pretend world, to test the chain in seconds without Webots.

The driving is the course's real `navigate-to` on a fake base, so its own
detours are tested too. The other skills only succeed or fail as told.
"""

from __future__ import annotations

from collections.abc import Iterable

from rdflib import URIRef

from isfr.knowledge.topology import edges
from isfr.planning.plans import Step
from isfr.skills.base import Skill, Termination
from isfr.skills.navigate_to import NavigateTo
from isfr.testing import FakeGoTo, FakeRobot, Scripted
from project.execution import NOT_SEEN
from project.knowledge import APARTMENT
from project.state import State


class SimulatedWorld:
    """`shut` edges cannot be driven and `gone` drinks are not there; the robot
    knows neither at the start. `fail` maps a skill to how often it fails."""

    def __init__(
        self,
        state: State,
        *,
        shut: Iterable[str] = (),
        gone: Iterable[URIRef] = (),
        fail: dict[str, int] | None = None,
    ) -> None:
        self.kg = state.kg
        self.robot = FakeRobot()
        shut = {URIRef(APARTMENT + name) for name in shut}
        self.shut = [e.hint for e in edges(self.kg) if e.iri in shut]
        self.gone = set(gone)
        self.fail = dict(fail or {})
        self.ran: list[str] = []

    def make_skill(self, step: Step) -> Skill:
        self.ran.append(step.skill)
        if step.skill == "navigate-to":
            return NavigateTo(self.robot, self.kg, *step.arguments, self._go_to)
        return Scripted(step.skill, verdict=self._verdict(step))

    def _go_to(self, goal) -> Skill:
        return FakeGoTo(self.robot, goal, goal not in self.shut, [])

    def _verdict(self, step: Step) -> Termination:
        if step.skill == "place-base-for" and step.arguments[0] in self.gone:
            return Termination.failed(NOT_SEEN)
        if self.fail.get(step.skill, 0) > 0:
            self.fail[step.skill] -= 1
            return Termination.failed(f"{step.skill} failed (simulated)")
        return Termination.succeeded()
