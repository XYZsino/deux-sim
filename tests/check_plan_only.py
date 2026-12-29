"""Planning must not advance physics, replay candidates, or move released packages."""
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tray-pick"))
from collect_continuous import compile_guide, physics_state
from packing import PackingMotion

model = mj.MjModel.from_xml_string("""
<mujoco><worldbody>
<body name="wrist"><joint name="turn"/><geom size=".01"/></body>
<body name="bread_1" pos=".1 0 0"><freejoint/><geom size=".01"/></body>
</worldbody><actuator><position joint="turn"/></actuator></mujoco>""")
data = mj.MjData(model)
mj.mj_forward(model, data)
initial = physics_state(model, data)
values = np.zeros(1)
control = SimpleNamespace(numpy=lambda: values, assign=lambda q: np.copyto(values, q))
sim = SimpleNamespace(state=None, step_count=1, pipeline=SimpleNamespace(
    solver=SimpleNamespace(mj_model=model, mj_data=data), control=SimpleNamespace(joint_target_q=control)))


def forbidden(*args, **kwargs):
    raise AssertionError("plan_only attempted a dynamics step or preview")


def guide(sim, session, **kwargs):
    assert session.plan_only
    motion = object.__new__(PackingMotion)
    motion.model, motion.data, motion.wrist_id = model, data, model.body("wrist").id
    motion.joint_ids = model.actuator_trnid[:, 0]
    motion.values = values
    motion.payload = "bread_1"
    body = data.body(motion.payload)
    motion.grasp_transform = motion.attachment(body)
    session.advance = motion.advance_kinematics
    for q in np.linspace(0., np.pi/2, 20):
        values[0] = q
        yield
    np.testing.assert_allclose(body.xpos, [0., .1, 0.], atol=1e-8)
    motion.payload = None
    for q in np.linspace(np.pi/2, 0., 20):
        values[0] = q
        yield
    np.testing.assert_allclose(body.xpos, [0., .1, 0.], atol=1e-8)
    return {"placement_targets_m": {"bread_1": body.xpos.tolist()}}


with patch("mujoco.mj_step", forbidden), patch("collect_continuous.rollout", forbidden):
    _, commands, placements = compile_guide(guide, sim, None, forbidden,
                                             dict(hz=50, targets=["bread_1"], mode="plan_only"),
                                             preview_state=initial)
assert data.time == 0 and len(commands) == 40 and "bread_1" in placements
