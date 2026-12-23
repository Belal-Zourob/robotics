"""The skill layer: the D2 contract, resolution by name, and course content.

- `base` is the D2 contract and nothing else — `Outcome`, `Termination`,
  `Atom`, `Skill`. No robot, no bridge, no I/O; imports anywhere.
- `registry` is resolution by name — `SkillSpec` (pure data) and
  `Registry`, which imports a skill's module only when `load` is called.
- `catalogue` is course content — the built-in skill table and
  `default_registry`.
- Concrete skills (`grasp`, and the learned skills from P1.3) are their own
  modules, imported on demand through the registry so `import isfr.skills`
  never drags in torch or a Webots client.

Re-exporting the light names here does not violate the rule against imports
in `isfr/__init__.py`: that rule keeps `import isfr` from pulling in Webots
or torch, and none of these names import anything heavy. Concrete skills
are deliberately not re-exported, for exactly that reason.
"""

from isfr.skills.base import Atom as Atom
from isfr.skills.base import Outcome as Outcome
from isfr.skills.base import Skill as Skill
from isfr.skills.base import Termination as Termination
from isfr.skills.catalogue import default_registry as default_registry
from isfr.skills.registry import Registry as Registry
from isfr.skills.registry import SkillSpec as SkillSpec
