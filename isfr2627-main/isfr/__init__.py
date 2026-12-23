"""Shared course platform for Intelligent Systems for Robotics.

Submodules are imported explicitly, e.g. ``from isfr.robot import Robot``.

This file deliberately re-exports nothing. Importing a submodule here would make
``import isfr`` pull in Webots, torch or ultralytics, and the package must stay
importable on a machine with no simulator and no model weights.

Resolve repository paths from ``__file__``, never from the ``ISFR_HOME``
environment variable, so data always comes from the same checkout as the code::

    from pathlib import Path
    import isfr
    REPO_ROOT = Path(isfr.__file__).resolve().parent.parent
"""
