"""Collect one 600-episode round of fixed-base tray pickups, grouped by initial scene."""
import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
import multiprocessing
import os
from pathlib import Path
import tempfile

import mujoco as mj
import numpy as np

from auto_grasp import attempt
from collection_plan import plan_episodes

ROOT = Path(__file__).resolve().parent


def build_sim():
    os.environ.update(TRAY_MODE="collection", TRAY_BATCH="1", TRAY_EPISODE="1")
    from scene import scene
    return scene.build(control_mode="joint_position")


@lru_cache(maxsize=1)
def load_physics(root):
    model = mj.MjModel.from_binary_path(str(root/"tray.mjb"))
    model.opt.timestep = 1 / 480
    return model, np.load(root/"home.npy")


def collect_layout(job):
    root, group = job
    layout = group[0]["layout_id"]
    destination = root/"replays"/str(layout)
    if destination.exists():
        return layout, "complete"
    model, home = load_physics(root)
    initial = None
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        folder = Path(tmp)/"layout"
        folder.mkdir()
        for episode in group:
            index = episode["episode_id"]
            rng = np.random.default_rng([episode["seed"], index])
            candidates = [[0., 0., 0., 0.], [-.0162,-.0016,-.0057,-.0998],
                          [-.0029,.0066,.0011,.2184], [.0014,.0051,-.0093,-.3477]]
            candidates.extend(rng.uniform([-.022,-.018,-.013,-.65],
                                          [.012,.018,.009,.65], (96, 4)))
            for number, adjustment in enumerate(candidates, 1):
                result = attempt(model, home, episode, np.asarray(adjustment))
                if isinstance(result, str):
                    continue
                if initial is None:
                    initial = result["qpos"][0]
                np.testing.assert_array_equal(initial, result["qpos"][0])
                np.savez_compressed(folder/f"{index}.npz", **result, adjustment=adjustment,
                                    attempts=number)
                break
            else:
                return layout, f"failed episode {index} after 100 trials ({result})"
        (folder/"complete.json").write_text(json.dumps(group))
        folder.rename(destination)
    return layout, "saved"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--round", type=int, choices=(1, 2, 3), required=True)
    parser.add_argument("--pilot", action="store_true")
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    root = ROOT/f"run/pick_hold2s_seed{args.seed}"
    (root/"replays").mkdir(exist_ok=True, parents=True)
    episodes = plan_episodes(args.seed)
    plan = root/"plan.json"
    if plan.exists() and json.loads(plan.read_text()) != json.loads(json.dumps(episodes)):
        raise ValueError("Plan changed. Use a new output directory.")
    if not plan.exists():
        plan.write_text(json.dumps(episodes))
    if not (root/"tray.mjb").exists():
        sim = build_sim()
        try:
            solver = sim.pipeline.solver
            solver._update_mjc_data(solver.mj_data, sim.model, sim.state)
            np.save(root/"home.npy", solver.mj_data.qpos)
            mj.mj_saveModel(solver.mj_model, str(root/"tray.mjb"))
        finally:
            sim.close()
    groups = defaultdict(list)
    start = (args.round-1)*600
    for episode in episodes[start:start+(8 if args.pilot else 600)]:
        groups[episode["layout_id"]].append(episode)
    failed = []
    with ProcessPoolExecutor(args.workers, mp_context=multiprocessing.get_context("spawn")) as pool:
        for layout, status in pool.map(collect_layout, [(root, group) for group in groups.values()]):
            print(layout, status, flush=True)
            if status.startswith("failed"):
                failed.append(layout)
    if failed:
        raise SystemExit(f"Rejected layouts {failed}")


if __name__ == "__main__":
    main()
