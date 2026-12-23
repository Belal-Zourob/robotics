import pytest
from derive import Call, Inconsistent, MetaAction, MetaActionError, derive, validate

from isfr.skills.base import Atom
from isfr.skills.catalogue import default_registry
from isfr.skills.registry import Registry, SkillSpec


@pytest.mark.parametrize(
    "call",
    [Call("missing", ()), Call("grasp", ("?x",)), Call("grasp", ("?unknown", "?p"))],
)
def test_invalid_calls(call):
    action = MetaAction("bad", ("?x", "?p"), (call,))
    with pytest.raises(MetaActionError):
        validate(action, default_registry(), {})


def test_cycle_and_nested_scope():
    a = MetaAction("a", (), (Call("b", ()),))
    b = MetaAction("b", (), (Call("a", ()),))
    with pytest.raises(MetaActionError, match="cycle"):
        validate(a, default_registry(), {"a": a, "b": b})
    b = MetaAction("b", (), (Call("release", ("?undeclared",)),))
    with pytest.raises(MetaActionError, match="undeclared"):
        validate(a, default_registry(), {"b": b})


def test_grasp_twice_is_inconsistent():
    action = MetaAction("twice", ("?x", "?p"), (Call("grasp", ("?x", "?p")),) * 2)
    with pytest.raises(Inconsistent, match="step 1.*gripper-at"):
        derive(action, default_registry(), {})


def test_nested_binding_and_alias_delete_before_add():
    inner = MetaAction("move", ("?a", "?b"), (Call("navigate-to", ("?a", "?b")),))
    outer = MetaAction("stay", ("?p",), (Call("move", ("?p", "?p")),))
    result = derive(outer, default_registry(), {"move": inner})
    assert Atom("at", ("?p",)) in result.effects
    assert Atom("at", ("?p",), True) not in result.effects
    assert set(result.preconditions) == {
        Atom("at", ("?p",)),
        Atom("reachable", ("?p", "?p")),
    }


def test_latest_effect_and_negative_requirements():
    registry = Registry()
    registry.register(SkillSpec("off", effects=(Atom("ready", negated=True),)))
    registry.register(
        SkillSpec(
            "on", preconditions=(Atom("ready", negated=True),), effects=(Atom("ready"),)
        )
    )
    good = MetaAction("toggle", (), (Call("off", ()), Call("on", ())))
    result = derive(good, registry, {})
    assert result.preconditions == ()
    assert result.effects == (Atom("ready"),)
    bad = MetaAction("bad", (), (Call("on", ()), Call("on", ())))
    with pytest.raises(Inconsistent, match="step 1"):
        derive(bad, registry, {})


def test_unmodified_requirement_keeps_its_initial_condition():
    registry = Registry()
    registry.register(SkillSpec("need", preconditions=(Atom("ready"),)))
    registry.register(SkillSpec("deny", preconditions=(Atom("ready", negated=True),)))
    action = MetaAction("bad", (), (Call("need", ()), Call("deny", ())))
    with pytest.raises(Inconsistent):
        derive(action, registry, {})
