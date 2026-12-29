"""Sensor grounding cannot depend on the hidden scene pose or simulate a rollout."""
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tray-pick"))
from curobo_motion import tray_contacts
from pickup import MOCHI_OPEN, MOCHI_PINCH
from sensor_skills import check_box, check_release, ground, release_frames, tune_mochi_grasp
from sensor_trial import station_model
from tray_perception import FLOOR, fit_pose, localize, recover_bags, refresh_pick, surface


def rejects(error, fn, *args):
    try:
        fn(*args)
    except error:
        return
    raise AssertionError(f"{fn.__name__} accepted invalid input")


# A 120 ms shift must fit inside the pinch, without delaying the release.
closing = np.linspace(MOCHI_OPEN, MOCHI_PINCH, 21)
hand = np.vstack([closing, np.tile(MOCHI_PINCH, (12, 1)), closing[::-1]])
original = hand.copy()
tune_mochi_grasp(hand, 50)
np.testing.assert_array_equal(hand[6:27], closing)
np.testing.assert_array_equal(hand[:6], np.tile(MOCHI_OPEN, (6, 1)))
np.testing.assert_array_equal(hand[27:], original[27:])
rejects(RuntimeError, tune_mochi_grasp, closing.copy(), 50)
rejects(RuntimeError, tune_mochi_grasp, closing[::-1].copy(), 50)
rejects(RuntimeError, tune_mochi_grasp, np.zeros_like(closing), 50)

model = mj.MjModel.from_xml_string("""
<mujoco><worldbody>
<body><joint name="turn" range="-30 30"/><geom size=".01"/></body>
<body name="bread_1" pos="7 8 9"><freejoint/><geom size=".01"/></body>
</worldbody><actuator><position joint="turn"/></actuator></mujoco>""")
station = station_model(model)
assert model.qpos0[1] == 7 and station.qpos0[1] == 0
origin = np.array([5.7, -10., FLOOR])
rotation = Rotation.from_euler("z", -87, degrees=True)
pose = fit_pose("bread", rotation.apply(surface("bread").data)+origin)
assert np.linalg.norm(pose["xyz"]-origin) < .002 and abs(pose["yaw_deg"]+87) < 1
with patch("mujoco.mj_step", side_effect=AssertionError):
    data, sources = ground(station, np.array([.2]), [pose])
    assert data.qpos[0] == .2 and np.allclose(data.qpos[1:4], sources["bread_1"])
    rejects(RuntimeError, ground, station, np.array([.2]), [])
    rejects(ValueError, ground, station, np.array([2.]), [pose])
    rejects(ValueError, ground, station, np.array([np.nan]), [pose])

k = np.array([[500., 0., 30.], [0., 500., 30.], [0., 0., 1.]])
transform = np.diag([1., -1., -1., 1.])
transform[:3, 3] = origin + [0., 0., 1.]
camera = SimpleNamespace(intrinsics=k, world_matrix=transform)
depth = np.ones((60, 60))
empty = np.full_like(depth, np.nan)
args = (np.ones((1, 60, 60), bool), np.array(["bread"]), np.array([.9]))
assert not localize(empty, k, transform, *args)
assert recover_bags(empty, camera, [], 1) == []
rejects(RuntimeError, refresh_pick, empty, camera, "bread_1", origin)
with patch("tray_perception.localize", return_value=[pose]) as fit:
    recovered = recover_bags(depth-.17, camera, [], 1)
    assert len(recovered) == 1 and recovered[0]["source"] == "depth"
    assert recover_bags(depth-.17, camera, recovered, 1) is recovered
    assert fit.call_count == 1
    assert refresh_pick(depth-.17, camera, "bread_1", origin+[.01, 0, 0]) == pose
    rejects(RuntimeError, refresh_pick, depth-.17, camera, "bread_1", origin+[.06, 0, 0])
rejects(ValueError, localize, depth, k, np.zeros((4, 4)), *args)
rejects(ValueError, localize, depth[:30], k, transform, *args)
assert check_release(depth, camera, origin)["cleared"]
assert not check_release(empty, camera, origin)["cleared"]
assert not check_release(depth-.04, camera, origin)["cleared"]
assert check_box(depth-.17, camera, sources)[1]
assert not check_box(depth-.04, camera, sources)[1]
assert not check_box(empty, camera, sources)[1]
assert release_frames([-.78, -1., -1., -.72, -.46, -1.1, 0.], 2) == [4, 6]
rejects(RuntimeError, release_frames, [-1., -.9], 1)
# Before the descent even the intended package must remain an obstacle.
model = mj.MjModel.from_xml_string("""
<mujoco><worldbody>
<body name="deux_right_hand_index_2"><joint/><geom size=".03"/></body>
<body name="mochi_1" pos=".05 0 0"><freejoint/><geom size=".03"/></body>
</worldbody></mujoco>""")
data = mj.MjData(model)
mj.mj_fwdPosition(model, data)
assert tray_contacts(model, None, None)(data)
assert not tray_contacts(model, "mochi_1", None)(data)
print("Sensor skills OK")
