"""Verify the hold window and the eight collected pilot trajectories."""
import json
from pathlib import Path

import numpy as np

from auto_grasp import HOLD_FRAMES, FPS, stable_hold

root = Path(__file__).parent/"run/pick_fixed_wrist_seed0"
assert HOLD_FRAMES == FPS*2
positions = np.tile([0., 0., .10], (HOLD_FRAMES, 1))
speed = np.zeros(HOLD_FRAMES)
contact = np.ones(HOLD_FRAMES, dtype=bool)
assert stable_hold(positions, speed, contact, 0.)
assert not stable_hold(positions[1:], speed, contact, 0.)
assert not stable_hold(positions, speed, contact, .06)
contact[20] = False
assert not stable_hold(positions, speed, contact, 0.)
contact[:] = True
speed[0] = .02
assert not stable_hold(positions, speed, contact, 0.)
speed[:] = 0.
positions[-1, 0] = .006
assert not stable_hold(positions, speed, contact, 0.)

initial = {}
for episode in json.loads((root/"plan.json").read_text())[:8]:
    layout = episode["layout_id"]
    index = episode["episode_id"]
    with np.load(root/"replays"/str(layout)/f"{index}.npz") as replay:
        q = replay["qpos"]
        np.testing.assert_array_equal(initial.setdefault(layout, q[0]), q[0])
        xyz = replay["target_xyz"]
        assert stable_hold(xyz, replay["speed"], replay["held"], xyz[0, 2])
        assert len(q) == len(replay["action"]) == len(xyz)
        assert np.all(np.isfinite(q))
        window = xyz[-HOLD_FRAMES:]
        drift = np.max(np.linalg.norm(window-window[0], axis=1))
        print(index, episode["target"], episode["hand"], len(q), round(drift*1000, 3), "mm")
