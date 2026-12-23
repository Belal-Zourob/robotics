"""Put the repository root on sys.path for bare `pytest` from a shell that
never sourced scripts/webots-env.sh.

There is no packaging (see CLAUDE.md), so `import isfr` otherwise needs the
env script. The shadowing this also fixes is subtler: ultralytics ships its
own top-level `tests` package, which without this sits ahead of the repo's
`tests/` on sys.path and breaks the `tests.skill_fixtures` imports in
tests/test_skills.py. Making `tests/` a real package (tests/__init__.py)
plus this prepend puts the repo's copy first.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
