"""Exercises isfr.testing's own helpers — the ones exercise Self Checks and
student project code import, so their contract is worth pinning down here."""

import pytest

from isfr.robot import BridgeError
from isfr.testing import FakeBridge, headless_robot


class _Boom(Exception):
    """Raised inside a headless_robot block to prove teardown still runs."""


def test_headless_robot_yields_a_bridge_and_a_connected_robot():
    with headless_robot() as (bridge, robot):
        assert isinstance(bridge, FakeBridge)
        # Already past the slow-joiner window: a reading is available with no
        # polling by the caller, which is the whole point of the helper.
        assert "x" in robot.pose()
        assert robot.describe()["devices"]


def test_headless_robot_applies_bridge_configuration_before_connecting():
    # has_gripper is read when Robot resolves devices from describe(), so a
    # helper that connected first and configured after would not see it.
    with (
        headless_robot(has_gripper=False) as (_, robot),
        pytest.raises(BridgeError, match="no gripper motor"),
    ):
        robot.gripper_close()


def test_headless_robot_rejects_an_unknown_knob():
    # Silently ignoring a typo would hand a Self Check a world it did not ask
    # for, and the assertion that then fails would point somewhere else.
    with pytest.raises(TypeError, match="has_grippr"), headless_robot(has_grippr=False):
        pass


def test_headless_robot_stops_the_bridge_on_exit():
    with headless_robot() as (bridge, _):
        assert bridge._thread.is_alive()
    assert not bridge._thread.is_alive()


def test_headless_robot_stops_the_bridge_when_the_body_raises():
    with pytest.raises(_Boom), headless_robot() as (bridge, _):
        raise _Boom
    assert not bridge._thread.is_alive()
