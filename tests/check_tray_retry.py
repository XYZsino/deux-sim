"""A failed transfer must leave no commands or physics changes in the compiled guide."""
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tray-pick"))
from collect_continuous import compile_guide, overlap_hand, physics_state
from packing import GraspLost, PackingMotion, TrajectoryUnavailable
from skill_metrics import counts

model = mj.MjModel.from_xml_string("""
<mujoco><worldbody><body><joint name="q"/><geom size=".1"/></body></worldbody>
<actuator><motor joint="q"/></actuator></mujoco>""")
data = mj.MjData(model)
command = np.zeros(1)
control = SimpleNamespace(numpy=lambda: command, assign=lambda q: np.copyto(command, q))
sim = SimpleNamespace(state=None, pipeline=SimpleNamespace(
    solver=SimpleNamespace(mj_model=model, mj_data=data), control=SimpleNamespace(joint_target_q=control)))


def step():
    data.ctrl[:] = command
    mj.mj_step(model, data)


def guide(sim, session, targets, checkpoint, retry_targets):
    if not retry_targets:
        for i in range(10):
            command[:] = i
            yield
        checkpoint("mochi_2", {"mochi_1": [1]})
        state.append(physics_state(model, data))
        command[:] = 999
        yield
        raise GraspLost("slip")
    assert retry_targets == {"mochi_2"}
    np.testing.assert_array_equal(state[0], physics_state(model, data))
    assert command[0] == 9
    for i in range(10, 20):
        command[:] = i
        yield
    return {"placement_targets_m": {"mochi_2": [2]}}


state = []
_, commands, placements = compile_guide(guide, sim, None, step, dict(hz=50, targets=["mochi_1", "mochi_2"]))
assert placements == {"mochi_1": [1], "mochi_2": [2]}
assert len(commands) == 20 and commands.max() < 20

# A narrower blend must be validated from the same initial state before playback.
state.clear()
initial = physics_state(model, data)
with patch("collect_continuous.rollout", side_effect=[({"success": False}, {}), ({"success": True}, {})]) as preview:
    _, accepted, _ = compile_guide(guide, sim, None, step, dict(hz=50, targets=["mochi_1", "mochi_2"]),
                                   preview_state=initial)
    first, second = preview.call_args_list
    assert first.args[1] is second.args[1] is initial
    assert not np.array_equal(first.args[2], accepted)
    np.testing.assert_array_equal(second.args[2], accepted)


# A failed box layout must not move the starting state or contaminate the next take.
sim.step_count = 1
initial = physics_state(model, data)
initial_control = command.copy()
attempts = []
trace = []


def layout_guide(sim, session, targets, checkpoint, retry_targets, layout):
    np.testing.assert_array_equal(physics_state(model, data), initial)
    np.testing.assert_array_equal(command, initial_control)
    assert sim.step_count == 1 and not retry_targets
    attempts.append(layout)
    if layout == "joint":
        command[:] = 999
        sim.step_count += 1
        yield
        raise RuntimeError("No open, reachable box cell")
    for i in range(20):
        command[:] = i
        yield
    return {"placement_targets_m": {layout: [1]}}


with patch("collect_continuous.rollout", return_value=({"success": True}, {})):
    _, accepted, placements = compile_guide(layout_guide, sim, None, step,
                                             dict(hz=50, targets=["bread_1", "bread_2"]),
                                             preview_state=initial, trace=trace)
assert attempts == ["joint", "default"]
assert trace == [dict(layout="joint", accepted=False, reason="No open, reachable box cell", skills=[]),
                 dict(layout="default", accepted=True, frames=len(accepted), skills=[dict(skill="preview", success=True)])]
assert placements == {"default": [1]} and accepted.max() < 20

# Reject every candidate if the full replay fails, even when the guide finished.
initial = physics_state(model, data)
initial_control = command.copy()
attempts.clear()
with patch("collect_continuous.rollout", return_value=({"success": False}, {})):
    try:
        compile_guide(layout_guide, sim, None, step, dict(hz=50, targets=["bread_1", "bread_2"]),
                      preview_state=initial)
    except RuntimeError as exc:
        assert "No continuous trajectory" in str(exc)
    else:
        raise AssertionError("An invalid trajectory was accepted")
assert attempts == ["joint", "default", "split_rows", "left_strip"]
np.testing.assert_array_equal(physics_state(model, data), initial)
np.testing.assert_array_equal(command, initial_control)

# Count a retry once per target and keep unreached stages out of the denominator.

events = [dict(skill="grasp", target="bread_1", success=ok) for ok in (False, True)]
events.append(dict(skill="grasp", target="bread_2", success=True))
metrics = counts([dict(planning_attempts=[dict(accepted=False, skills=events), trace[1]], success=True)])
assert metrics == dict(grasp_bread=(1, 2), first_plan=(0, 1), recovered=(1, 1), episode=(1, 1))
events.extend(dict(skill="preview", success=ok, grouped=True, bag_collisions=[] if ok else ["hit"])
              for ok in (False, True))
metrics = counts([dict(planning_attempts=[dict(accepted=True, skills=events)], success=True)])
assert metrics["preview"] == metrics["collision_free"] == (0, 1)
assert metrics["grouped"] == metrics["first_plan"] == (1, 1)

# A Cartesian fallback must still pass the swept mesh check before any command is emitted.
motion = SimpleNamespace(model=model, interaction_target="bread_1", payload=None, scratch=data,
                         swept_clear=lambda *args, **kwargs: False)
for follow in (False, True):
    with patch("curobo_motion.tray_contacts", return_value=lambda data: "blocked"), \
            patch("curobo_motion.optimize", side_effect=[RuntimeError("seed failed"), (np.zeros((2, 7)), .02)]) as fit:
        try:
            next(PackingMotion.optimized_move(motion, None, contact=True, follow=follow))
        except TrajectoryUnavailable as exc:
            assert "seed failed" in str(exc)
            assert ("swept collision" in str(exc)) == follow
        else:
            raise AssertionError("An unchecked contact motion was emitted")
        assert [call.kwargs["retime"] for call in fit.call_args_list] == ([True, False] if follow else [True])

# Sensor approaches use graph planning first. A retreat retains its calibrated path first.
motion.sensor_guided = True
for follow, contact, expected in ((False, False, [True, False, False]),
                                  (True, False, [False, False, True]), (True, True, [False, False])):
    with patch("curobo_motion.tray_contacts", return_value=lambda data: "blocked"), \
            patch("curobo_motion.optimize", return_value=(np.zeros((2, 7)), .02)) as fit:
        try:
            next(PackingMotion.optimized_move(motion, None, contact=contact, follow=follow))
        except TrajectoryUnavailable as exc:
            assert "swept collision" in str(exc)
        else:
            raise AssertionError("An unchecked graph motion was emitted")
        assert [call.kwargs["graph"] for call in fit.call_args_list] == expected

# Merge only independent movements. Never cut through an existing simultaneous motion.
sequence = np.array([[1., 0.], [2., 0.], [2., .3], [2., .6],
                     [2., .4], [2., .2], [3., .2], [4., .2]])
joins = [(2, 2, False), (6, 2, True)]
merged = overlap_hand(sequence, [1], joins)
np.testing.assert_array_equal(merged, [[1., .3], [2., .6], [3., .4], [4., .2]])
np.testing.assert_array_equal(overlap_hand(merged, [1], [(2, 2, False)]), merged)
assert len(overlap_hand(sequence, [1], joins * 2)) == 4

# A failed overlapped replay must leave the original timing available at the same blend.
two = mj.MjModel.from_xml_string("""
<mujoco><worldbody><body><joint name="a"/><joint name="b" axis="1 0 0"/><geom size=".1"/></body></worldbody>
<actuator><motor joint="a"/><motor joint="b"/></actuator></mujoco>""")
pair = mj.MjData(two)
shadow = SimpleNamespace(state=None, step_count=1, pipeline=SimpleNamespace(
    solver=SimpleNamespace(mj_model=two, mj_data=pair), control=SimpleNamespace(joint_target_q=control)))
panel = SimpleNamespace(gripper=SimpleNamespace(coords=[1]), ik=SimpleNamespace(arm_dofs=[0]))


def separate(sim, session, **kwargs):
    for i in range(10):
        pair.ctrl[0] = i / 10
        yield
    session.overlap(.1)
    for i in range(10):
        pair.ctrl[1] = i / 10
        yield
    return {"placement_targets_m": {}}


with patch("collect_continuous.rollout", side_effect=[({"success": False}, {}), ({"success": True}, {})]) as replay:
    _, accepted, _ = compile_guide(separate, shadow, panel, lambda: None, dict(hz=50, targets=["bread_1"]),
                                   preview_state=physics_state(two, pair))
    assert [len(call.args[2]) for call in replay.call_args_list] == [15, 20]
    assert len(accepted) == 20
