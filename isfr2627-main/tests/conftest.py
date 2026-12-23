"""Shared fixtures for tests that need a robot but no simulator (P1.9).

Both wrap isfr.testing.headless_robot(), which is also what an exercise Self
Check would call directly. Tests wanting a differently configured world --
no gripper, no inertial unit -- call it themselves rather than adding a
fixture per world.
"""

import pytest

from isfr.testing import headless_robot


@pytest.fixture
def bridge(robot_and_bridge):
    return robot_and_bridge[0]


@pytest.fixture
def robot(robot_and_bridge):
    return robot_and_bridge[1]


@pytest.fixture
def robot_and_bridge():
    # One underlying context manager, so `bridge` and `robot` in the same test
    # refer to the same pair rather than standing up two of them.
    with headless_robot() as pair:
        yield pair


@pytest.fixture
def small_kg():
    from isfr.testing import small_map

    return small_map()
