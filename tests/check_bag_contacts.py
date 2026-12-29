"""Regression for an early finger strike followed by a valid grasp and release."""
from pathlib import Path
import sys

import mujoco as mj

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tray-pick"))
from collect_continuous import BagContacts


model = mj.MjModel.from_xml_string("""
<mujoco>
  <option timestep=".002"/>
  <worldbody>
    <geom name="tray_floor_1" type="plane" size="1 1 .1"/>
    <geom name="bakery_box_left_1" type="sphere" pos=".5 0 .05" size=".05"/>
    <body name="bread_1"><freejoint/><geom size=".05"/></body>
    <body name="deux_right_hand_index_2"><freejoint/><geom size=".05"/></body>
    <body name="mochi_1"><freejoint/><geom size=".05"/></body>
    <body name="bread_2"><freejoint/><geom size=".05"/></body>
  </worldbody>
</mujoco>""")
data = mj.MjData(model)


def pose(bag=0., height=.049, finger=-1., mochi=1., second=2.):
    for i, (x, z) in enumerate(((bag, height), (finger, height), (mochi, .05), (second, .05))):
        data.qpos[7*i:7*i+3] = x, 0., z
    mj.mj_forward(model, data)


def monitor():
    pose()
    return BagContacts(model, data, ["bread_1", "bread_2", "mochi_1"])


def grasp(trace):
    pose(finger=-.099)
    trace.observe(data, 100)
    pose(height=.10, finger=-.099)
    trace.observe(data, 120)
    pose()
    trace.observe(data, 200)


clean = monitor()
clean.observe(data, 0)
grasp(clean)
assert clean.collisions() == []
pose(height=.10, finger=-.099)
clean.observe(data, 201)
assert clean.collisions() == [dict(bag="bread_1", other="right_hand", time_s=.402)]
early = monitor()
pose(finger=-.099)
early.observe(data, 2)
grasp(early)
assert early.collisions() == [dict(bag="bread_1", other="right_hand", time_s=.004)]
for sample, expected in ((dict(mochi=.099), "mochi_1"), (dict(bag=.401), "bakery_box_left_1"),
                         (dict(second=.099), "bread_2")):
    trace = monitor()
    pose(**sample)
    trace.observe(data, 3)
    pose()
    trace.observe(data, 4)
    hit, = trace.collisions()
    assert {hit["bag"], hit["other"]} == {"bread_1", expected}, hit
    assert hit["time_s"] == .006
