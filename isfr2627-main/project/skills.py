"""Which real skill carries out which step of the plan, in Webots. The counterpart of
simulation.py."""

from __future__ import annotations

from isfr.knowledge.graph import KnowledgeGraph
from isfr.planning.plans import Step
from isfr.robot import Robot
from isfr.skills.base import Skill
from isfr.skills.go_to import load_policy
from project.hand import PlaceBase, PutDown, Reach, Seen, Take
from project.perception import Detector
from project.webots import ROUTE_TICKS, DriveRoute, LookFor


class WebotsSkills:
    def __init__(
        self, robot: Robot, kg: KnowledgeGraph, tell=None, detector=None
    ) -> None:
        self.robot, self.kg, self.tell = robot, kg, tell
        self.policy = load_policy()  # once, not for every edge
        self.stood: dict = {}
        self.seen = Seen()  # what one arm skill found out, for the next
        self._detector = detector

    @property
    def detector(self):
        if self._detector is None:
            self._detector = Detector()
        return self._detector

    def make_skill(self, step: Step) -> Skill:
        robot, seen = self.robot, self.seen
        if step.skill == "navigate-to":
            skill = DriveRoute(
                robot, self.kg, *step.arguments, self.policy, self.stood, self.tell
            )
            skill.max_ticks = ROUTE_TICKS
            return skill
        if step.skill == "place-base-for":
            drink, place = step.arguments
            aim = self.stood[place]
            look = LookFor(robot, self.kg, drink, place, aim, self.detector, self.stood)
            return PlaceBase(robot, seen, look)
        if step.skill == "reach-to":
            return Reach(robot, seen)
        if step.skill == "grasp":
            return Take(robot, seen)
        if step.skill == "hand-over":
            return PutDown(robot, seen)
        raise NotImplementedError(f"{step.skill} has no Webots version")
