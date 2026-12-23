"""One detection: a COCO class at a position relative to the robot."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Detection:
    """``x`` and ``y`` are metres in the robot's base frame, x ahead and y left.

    ``source`` names the world object the stub detector saw, so a check can
    say which object was grounded where. A real detector leaves it None, and
    grounding never writes it to the graph.
    """

    coco: str
    confidence: float
    x: float
    y: float
    source: str | None = None
