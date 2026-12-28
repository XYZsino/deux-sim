"""Replay saved picks without rendering: fingers read 0 N before contact, press while holding, 0 N once opened.

The idle hand must read 0 N too, so use layouts where the breadbag (newer than the layouts) clears it."""
from contextlib import ExitStack
from pathlib import Path
import sys
import time

import numpy as np

import collect_episode
from collect_episode import FPS, open_layout

collect_episode.policy_cameras = lambda *_: (None, None, None)


def check(folder):
    from scene import finger_forces, hand_contacts

    with ExitStack() as stack:
        sim, meta, actions, _, dofs, *_ = open_layout(folder, stack)
        side, target = meta["side"], meta["target"]
        other = "left" if side == "right" else "right"
        fingers = [i for i, name in enumerate(meta["joint_names"]) if f"{side}_hand" in name or f"hand_{side[0]}" in name]
        assert len(fingers) == 7, meta["joint_names"]
        ctrl = sim.pipeline.control.joint_target_q
        values = ctrl.numpy()
        spent = []

        def step(action):
            values[dofs] = action
            ctrl.assign(values)
            sim.step_teleop()
            started = time.perf_counter()
            force = finger_forces(sim)
            spent.append(time.perf_counter() - started)
            assert force[other] == [0., 0., 0.], force
            return force[side]

        assert step(actions[0]) == [0., 0., 0.]
        for i in range(len(actions) * FPS // meta["hz"]):
            held = step(actions[i * meta["hz"] // FPS])
        assert target in hand_contacts(sim)[side] and min(held) > 1, held
        opened = actions[-1].copy()
        opened[fingers] = actions[0][fingers]
        released = next((n for n in range(1, 16) if step(opened) == [0., 0., 0.]), None)
        assert released, "Fingers still report force 0.5 s after opening"
        print(f"{folder.name}: holding {np.round(held, 1).tolist()} N, 0 N {released} frame(s) after opening, "
              f"{1000 * np.median(spent):.2f} ms per read")


for name in sys.argv[1:] or ("layouts/layout_1/right_cola", "layouts/layout_1/left_cola"):
    check(Path(name))
