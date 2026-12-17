"""Check local IK against MuJoCo FK and verify the solver never edits the live state."""
from types import SimpleNamespace

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from motion_primitives import Motion, solve_wrist_ik


def check():
    joints = []
    for i, axis in enumerate(("1 0 0", "0 1 0", "0 0 1", "0 0 1", "0 1 0", "1 0 0", "0 0 1")):
        joint_type = "slide" if i < 3 else "hinge"
        joints.append(f'<body><joint name="j{i}" type="{joint_type}" axis="{axis}" range="-1 1"/>'
                      '<geom type="sphere" size=".01" mass=".01"/>')
    xml = ('<mujoco><compiler angle="radian"/><worldbody>' + ''.join(joints)
           + '<body name="wrist"/>' + '</body>'*7 + '</worldbody></mujoco>')
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    motion = Motion.__new__(Motion)
    motion.model, motion.data = model, data
    motion.wrist_id = model.body("wrist").id
    motion.arm_joints = np.arange(7)
    target = np.array([.12, -.11, .03])
    rotation = Rotation.from_euler("xyz", [.2, -.1, .3]).as_matrix()
    before = data.qpos.copy()
    solution = motion.solve_ik(target, rotation)
    assert np.array_equal(data.qpos, before)
    fk = mujoco.MjData(model)
    fk.qpos[:] = solution
    mujoco.mj_kinematics(model, fk)
    assert np.linalg.norm(fk.xpos[motion.wrist_id] - target) < .001
    assert np.allclose(fk.xmat[motion.wrist_id].reshape(3, 3), rotation, atol=.01)
    for pos, rot in [([3, 0, 0], rotation), (target, -np.eye(3)), (target*np.nan, rotation)]:
        try:
            motion.solve_ik(pos, rot)
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid or unreachable pose accepted")
    assert np.array_equal(data.qpos, before)

    nearest = solve_wrist_ik(model, data, motion.arm_joints, motion.wrist_id,
                             [3, 0, 0], rotation, closest=True)
    assert np.all(nearest >= model.jnt_range[:, 0]) and np.all(nearest <= model.jnt_range[:, 1])
    assert np.array_equal(data.qpos, before)

    motion.values = before.copy()
    motion.joint_ids = np.arange(7)
    motion.axes = np.array([3, 4, 5, 0])
    motion.hz = 10
    motion.ctrl = SimpleNamespace(assign=lambda values: data.qpos.__setitem__(slice(None), values))
    samples = []
    for _ in motion.move([0, 1], [.2, -.1], .5, check=lambda: samples.append(motion.values[0]), tolerance=.001):
        pass
    assert np.allclose(samples, [.04, .08, .12, .16, .20])
    assert np.allclose(motion.measured([0, 1]), [.2, -.1])
    path = [motion.values[1:3].copy() for _ in motion.move([1, 2], [.1, 0], .4, bend=[0, .4])]
    assert np.allclose(path[1], [0, .2]) and np.allclose(path[-1], [.1, 0])
    path = [motion.values[1:3].copy() for _ in motion.move([1, 2], [.5, .5], .4, windows=[[0, .5], [.5, 1]])]
    assert np.allclose(path[1], [.5, 0]) and np.allclose(path[-1], [.5, .5])
    for kwargs in [dict(bend=[2]), dict(windows=[[.5], [.5]]), dict(windows=[[0], [np.nan]])]:
        with np.testing.assert_raises(ValueError):
            list(motion.move(1, .2, .4, **kwargs))
    try:
        list(motion.move(0, 2, .2))
    except ValueError:
        pass
    else:
        raise AssertionError("Outside joint range")


if __name__ == "__main__":
    check()
    print("Joint interpolation, feedback, limits and world-frame wrist IK passed.")
