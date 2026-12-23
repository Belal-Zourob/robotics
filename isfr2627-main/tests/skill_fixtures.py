"""A skill in its own module so tests can prove Registry.load defers the
import: nothing else imports this, so its presence in sys.modules means
load() ran."""

from isfr.skills.base import Skill, Termination


class Tap(Skill):
    name = "tap"

    def can_start(self, state):
        return True

    def step(self, obs):
        pass

    def is_done(self, state):
        return Termination.succeeded()


class NotASkill:
    """Not a Skill subclass — for testing Registry.load's guard against a
    SkillSpec.implementation string that resolves to the wrong thing."""
