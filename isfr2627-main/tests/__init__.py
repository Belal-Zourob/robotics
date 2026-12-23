"""Marks `tests/` as a regular package.

Without this, `from tests.skill_fixtures import ...` resolves to whichever
top-level `tests` package is first on `sys.path`. `ultralytics` (a
requirements.txt dependency) ships its own `tests/` into site-packages,
which shadows this directory and breaks collection. A regular package
here wins because the repo root precedes site-packages on the path.
"""
