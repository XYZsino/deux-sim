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
import time

import mujoco as mj
import numpy as np

from auto_grasp import attempt
from collection_plan import plan_episodes

ROOT = Path(__file__).resolve().parent


def build_sim(box_shift_right=0.):
    os.environ.update(TRAY_MODE="collection", TRAY_BATCH="1", TRAY_EPISODE="1",
                      TRAY_BOX_SHIFT_RIGHT=str(box_shift_right))
    from scene import scene
    return scene.build(control_mode="joint_position")


@lru_cache(maxsize=1)
def load_physics(root):
    model = mj.MjModel.from_binary_path(str(root/"tray.mjb"))
    model.opt.timestep = 1 / 480
    return model, np.load(root/"home.npy")


def side_after_contact(episode, obstacle, previous, count):
    positions = episode["positions"]
    target = np.asarray(positions[episode["target"]][:2])
    dy = target[1] - positions[obstacle][1]
    if abs(dy) > .025:
        direction = np.sign(dy)
    else:
        # For a blocker directly behind the target, try the less crowded side first.
        neighbors = np.array([p[:2] for n, p in positions.items() if n != episode["target"]])
        def room(sign):
            return np.linalg.norm(neighbors - (target + [0., sign*.055]), axis=1).min()
        direction = 1 if room(1) > room(-1) else -1
        if count % 4 in (2, 3):
            direction *= -1
    distances = (.050, .035, .065, .045)
    offset = direction * distances[count % len(distances)]
    return float(offset if offset != previous else direction*.040)


def next_route(episode, failure, lateral, contacts, detours):
    if detours >= 2:
        return 0.
    if failure in ("blocked box approach", "box contact before transfer"):
        # The box is on the robot's right, at negative tray Y.
        return .055 if lateral < .05 else .075
    if failure.startswith(("blocked approach:", "distractor contact:")):
        return side_after_contact(episode, failure.split(":")[1], lateral, contacts)
    if failure == "wrist orientation outside 10 degrees":
        # A different entry point can reach the same fixed wrist orientation.
        return -.050 if lateral > 0 else .050
    return 0.


def collect_layout(job):
    root, group, watch = job
    layout = group[0]["layout_id"]
    destination = root/"replays"/str(layout)
    if destination.exists():
        return layout, "complete"
    model, home = load_physics(root)
    pending = root/"pending"/str(layout)
    pending.mkdir(parents=True, exist_ok=True)
    initial = None
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        folder = Path(tmp)/"layout"
        folder.mkdir()
        for episode in group:
            index = episode["episode_id"]
            saved = pending/f"{index}.npz"
            progress = pending/f"{index}.tries"
            if saved.exists():
                with np.load(saved) as prior:
                    start = prior["qpos"][0]
                if initial is None:
                    initial = start
                np.testing.assert_array_equal(initial, start)
                os.link(saved, folder/saved.name)
                continue
            checkpoint_state = json.loads(progress.read_text()) if progress.exists() else 0
            if isinstance(checkpoint_state, int):
                checkpoint_state = {"block": checkpoint_state}
            block = checkpoint_state["block"]
            rng = np.random.default_rng([episode["seed"], index, block])
            candidates = [] if block else [[0.,0.,0.], [-.0162,-.0016,-.0057], [-.0029,.0066,.0011]]
            candidates.extend(rng.uniform([-.022,-.018,-.013], [.012,.018,.009],
                                          (100-len(candidates), 3)))
            lateral = checkpoint_state.get("lateral", 0.)
            contacts = checkpoint_state.get("contacts", 0)
            detours = checkpoint_state.get("detours", 0)
            last_grip = checkpoint_state.get("grip")
            grips = iter(candidates)
            for number in range(1, 101):
                adjustment = last_grip if lateral and last_grip is not None else next(grips)
                last_grip = np.asarray(adjustment).tolist()
                observer = None
                if watch and multiprocessing.current_process().name.endswith("-1"):
                    start_time = time.monotonic()
                    def observer(qpos, frame):
                        # Display this worker at simulation time; the other workers run unrestricted.
                        time.sleep(max(0., start_time + frame/30 - time.monotonic()))
                        snapshot = dict(episode=index, target=episode["target"], hand=episode["hand"],
                                        attempt=block*100+number, lateral_cm=round(100*lateral, 1), frame=frame, time=time.time(),
                                        qpos=qpos.tolist())
                        tmp_path = root/"live.tmp"
                        tmp_path.write_text(json.dumps(snapshot))
                        tmp_path.replace(root/"live.json")
                result = attempt(model, home, episode, np.asarray(adjustment), observer, lateral)
                if isinstance(result, str):
                    lateral = next_route(episode, result, lateral, contacts, detours)
                    detours = detours + 1 if lateral else 0
                    contacts += int(result.startswith(("blocked approach:", "distractor contact:")))
                    continue
                if initial is None:
                    initial = result["qpos"][0]
                np.testing.assert_array_equal(initial, result["qpos"][0])
                np.savez_compressed(folder/f"{index}.npz", **result, adjustment=adjustment,
                                    attempts=block*100+number, lateral_m=lateral)
                os.link(folder/saved.name, saved)
                break
            else:
                checkpoint = progress.with_suffix(".tmp")
                checkpoint.write_text(json.dumps(dict(block=block+1, lateral=lateral, contacts=contacts,
                                                       detours=detours, grip=last_grip)))
                checkpoint.replace(progress)
                return layout, f"retry episode {index} after {(block+1)*100} trials ({result})"
        (folder/"complete.json").write_text(json.dumps(group))
        folder.rename(destination)
    return layout, "saved"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--round", type=int, choices=(1, 2, 3), nargs="+", required=True)
    parser.add_argument("--pilot", action="store_true")
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--watch", action="store_true", help="Run one worker at simulation time for live viewing")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be positive")
    root = ROOT/f"run/pick_fixed_wrist_seed{args.seed}"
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
    for round_number in sorted(set(args.round)):
        start = (round_number-1)*600
        for episode in episodes[start:start+(8 if args.pilot else 600)]:
            groups[episode["layout_id"]].append(episode)
    todo = [group for layout, group in groups.items()
            if not (root/"replays"/str(layout)/"complete.json").is_file()]
    with ProcessPoolExecutor(args.workers, mp_context=multiprocessing.get_context("spawn")) as pool:
        while todo:
            retry = []
            for group, (layout, status) in zip(todo, pool.map(collect_layout, [(root, g, args.watch) for g in todo])):
                print(layout, status, flush=True)
                if status.startswith("retry"):
                    retry.append(group)
            todo = retry
    for layout, group in groups.items():
        directory = root/"replays"/str(layout)
        assert (directory/"complete.json").is_file()
        assert all((directory/f"{e['episode_id']}.npz").is_file() for e in group)
    print("Completed episodes:", sum(map(len, groups.values())), flush=True)


if __name__ == "__main__":
    main()
