"""Controlled planner skills bind from JSON plan steps and dispatch to controlled_tools."""
import json
import sys
from types import ModuleType, SimpleNamespace

from skill_runtime import bind

calls = []
fake = ModuleType("controlled_tools")
fake.scan_object = lambda sim, context, session: {"objects": {}}
fake.get_hand_state = lambda sim, session: {"left": "empty"}
fake.get_grasp_options = lambda sim, session, context, object, track: [object, track]
fake.select_object = lambda sim, session, context, object, x, y: [object, x, y]


def act(name):
    def routine(sim, session, context, **args):
        calls.append((name, args))
        yield
        return name
    return routine


for name in ("move_to", "fold_arms", "pick", "place"):
    setattr(fake, name, act(name))
sys.modules["controlled_tools"] = fake
live = SimpleNamespace(sim="sim", session="session", ns={"delivery_context": {}})


def run(step):
    gen = bind(json.dumps(step), {}).run(live, {}, None)
    try:
        while True:
            next(gen)
    except StopIteration as done:
        return done.value


assert run(dict(skill="scan_object")) == {"objects": {}}
assert run(dict(skill="get_hand_state")) == {"left": "empty"}
assert run(dict(skill="get_grasp_options", object="cola")) == ["cola", None]
assert run(dict(skill="select_object", object="gopizza", x=5.54, y=-8.7)) == ["gopizza", 5.54, -8.7]
assert run(dict(skill="move_to", dx=.03)) == "move_to" and calls[-1] == ("move_to", dict(dx=.03, dy=0., dz=0.))
assert run(dict(skill="pick", hand="right", object="gopizza", track="gopizza_2")) == "pick"
assert calls[-1] == ("pick", dict(hand="right", object="gopizza", track="gopizza_2"))
assert run(dict(skill="place", hand="left")) == "place"
assert run(dict(skill="fold_arms")) == "fold_arms"
# The manager forwards a JSON skill without arguments by bare name (manager_node.start_skill).
for name in ("scan_object", "get_hand_state", "fold_arms"):
    assert bind(name, {}).name == name
try:
    next(bind("get_hand_state", {}).run(live, {}, None))
except StopIteration as done:
    assert done.value == {"left": "empty"}
else:
    raise AssertionError("get_hand_state should finish without stepping")
for name in ("move_to", "pick", "select_object"):  # skills with fields still need JSON
    try:
        bind(name, {})
    except ValueError:
        continue
    raise AssertionError(f"accepted bare {name}")

for bad in (dict(skill="pick", hand="middle", object="cola"),
            dict(skill="pick", hand="right", object="mochi"),
            dict(skill="pick", hand="right"),
            dict(skill="move_to", dx=float("nan")),
            dict(skill="move_to", dx=.1, yaw=1.),
            dict(skill="place", hand="right", object="cola"),
            dict(skill="scan_object", hand="right"),
            dict(skill="select_object", object="gopizza", x=5.54),
            dict(skill="select_object", object="gopizza", x="5.54", y=-8.7)):
    try:
        bind(json.dumps(bad), {})
    except ValueError:
        continue
    raise AssertionError(f"accepted {bad}")
print("controlled skills ok")
