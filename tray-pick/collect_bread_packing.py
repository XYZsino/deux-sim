"""Extend successful right-hand bread pickups into box placement demonstrations."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import multiprocessing
import time
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from assets.bakery_box import BOARD, DEPTH, WIDTH as BOX_WIDTH
from assets.handle_box import HEIGHT
from auto_grasp import FPS, HOLD_FRAMES, MAX_DRIFT, MAX_SPEED, attempt, box_pickup_collision_mask
from collection_plan import plan_episodes
from collect_grasps import ROOT, build_sim, load_physics, next_route
from deux_robot import SOURCE_HAND_OPEN
from layout import ITEM_WIDTH, packing_box_origin
from packing import PackingMotion, collision_points, pack

SOURCE = ROOT/"run/pick_fixed_wrist_seed0"
DESTINATION = ROOT/"run/right_bread_packing_seed0"
BOX = np.array(packing_box_origin(BOX_WIDTH))
BOX_SHIFT_RIGHT = .06
TRANSFER_MARGIN_DEG = 2.


def prepare_packing_model(destination, shift):
    destination.mkdir(parents=True, exist_ok=True)
    if (destination/"tray.mjb").exists():
        return
    sim = build_sim(shift)
    try:
        solver = sim.pipeline.solver
        solver._update_mjc_data(solver.mj_data, sim.model, sim.state)
        np.save(destination/"home.npy", solver.mj_data.qpos)
        mj.mj_saveModel(solver.mj_model, str(destination/"tray.mjb"))
    finally:
        sim.close()
INSTRUCTION = "Pick up the bread bag with your right hand and place it in the box."


class RecordedPackingMotion(PackingMotion):
    def __init__(self, model, data):
        self.model, self.data = model, data
        self.values = data.ctrl.copy()
        self.ctrl = SimpleNamespace(assign=lambda values: np.copyto(data.ctrl, values))
        self.hz = FPS
        self.joint_ids = model.actuator_trnid[:, 0]
        names = [model.joint(joint).name for joint in self.joint_ids]
        self.axes = [names.index("deux_lift_joint")]
        self.arm = np.array([i for i, name in enumerate(names) if name.startswith("deux_arm_r_joint")])
        self.fingers = np.array([i for i, name in enumerate(names) if name.startswith("deux_right_hand_")])
        self.wrist_id = model.body("deux_right_arm_hand").id
        self.panel = SimpleNamespace(gripper=SimpleNamespace(open_q=np.array(SOURCE_HAND_OPEN["right"])))
        self.configure_ik()


def extend(episode, pickup=None, destination=DESTINATION, observe=None):
    for margin in (.034, .022, .014):
        index, error = extend_with_clearance(episode, margin, pickup, destination, observe)
        if error is None or "wrist IK" not in error:
            break
    return index, error


def extend_with_clearance(episode, margin, pickup, destination, observe):
    index, target = episode["episode_id"], episode["target"]
    layout = str(episode["layout_id"])
    output = destination/"replays"/layout
    output.mkdir(parents=True, exist_ok=True)
    final = output/f"{index}.npz"
    if final.exists():
        return index, None
    shift = episode.get("box_shift_right", 0.)
    box = np.array(packing_box_origin(BOX_WIDTH, shift)) if shift else BOX
    model, _ = load_physics(destination if shift else SOURCE)
    data = mj.MjData(model)
    if pickup is None:
        with np.load(SOURCE/"replays"/layout/f"{index}.npz") as replay:
            pickup = dict(replay)
    data.qpos[:] = pickup["qpos"][-1]
    data.qvel[:] = pickup["qvel"][-1]
    data.ctrl[:] = pickup["action"][-1]
    prefix = {key: pickup[key][:-1] for key in ("qpos", "qvel", "action")}
    lift = np.asarray(pickup["lift"]).ravel()[-1]
    mj.mj_forward(model, data)
    names = [model.body(b).name for b in model.geom_bodyid]
    other = np.isin(names, list(episode["positions"].keys()-{target}))
    moving = np.array([n in episode["positions"] or n.startswith("deux_") for n in names])
    forbidden = other[:, None] & moving[None, :]
    forbidden |= forbidden.T
    robot_box = box_pickup_collision_mask(model, "")

    def contacts(_):
        hands = {"left": [], "right": []}
        for contact in data.contact:
            if contact.dist > 0:
                continue
            a, b = (names[g] for g in contact.geom)
            for item, link in ((a,b), (b,a)):
                if item == target:
                    for hand in hands:
                        if link.startswith(f"deux_{hand}_hand_"):
                            hands[hand] = [target]
        return hands

    motion = RecordedPackingMotion(model, data)
    rows = []
    motion.stage = "인양 준비"
    if shift:
        # Leave reserve for tracking error at the joint limits during the transfer.
        lower, upper = motion.bounds
        reserve = np.deg2rad(TRANSFER_MARGIN_DEG * 2)
        motion.bounds = np.array([lower+reserve, upper-reserve])
    def record_step():
        if observe is not None and len(rows) % 4 == 0:
            observe(data.qpos, len(rows), motion.stage)
        rows.append((data.qpos.copy(), data.qvel.copy(), data.ctrl.copy()))
        for _ in range(round(1/(FPS*model.opt.timestep))):
            mj.mj_step(model, data)
            pairs = data.contact.geom
            active = data.contact.dist <= 0
            if np.any(robot_box[pairs[:, 0], pairs[:, 1]] & active):
                hit = np.flatnonzero(robot_box[pairs[:, 0], pairs[:, 1]] & active)[0]
                hit_names = [model.geom(g).name for g in pairs[hit]]
                raise RuntimeError(f"Robot contacted the box {hit_names} at {motion.pose()[0].round(3)}")
            if np.any(forbidden[pairs[:, 0], pairs[:, 1]] & active):
                raise RuntimeError("Contact with a distractor while packing")
        mj.mj_forward(model, data)
        if shift and motion.stage == "상자 위로 이동":
            measured = motion.measured(motion.arm)
            limits = model.jnt_range[motion.joint_ids[motion.arm]]
            margin = np.minimum(measured-limits[:, 0], limits[:, 1]-measured)
            if np.min(margin) < np.deg2rad(TRANSFER_MARGIN_DEG):
                raise RuntimeError("Transfer wrist path too close to a joint limit")

    try:
        for _ in pack(None, None, (target,), None, box, contacts, box[2]+HEIGHT+margin,
                      held_motion=motion):
            record_step()
        motion.stage = "바닥에 놓은 뒤 2초 확인"
        body = data.body(target)
        origin = body.xpos.copy()
        floor = next(i for i,name in enumerate(model.geom(i).name for i in range(model.ngeom))
                     if name.startswith("bakery_box_floor_"))
        for _ in range(HOLD_FRAMES):
            record_step()
            supported = any(floor in c.geom and body.id in model.geom_bodyid[c.geom] and c.dist <= .001
                            for c in data.contact)
            if (not supported or contacts(None)["right"] or body.xmat[8] < .90
                    or np.linalg.norm(body.xpos-origin) > MAX_DRIFT
                    or np.linalg.norm(data.cvel[body.id, 3:]) > MAX_SPEED):
                raise RuntimeError("Bag did not remain upright and released on the box floor for 2 seconds")
        bounds = collision_points(model, data, model.body(target).id)
        if np.any(np.abs(bounds[:, :2]-box[:2]) > [DEPTH/2-BOARD, BOX_WIDTH/2-BOARD]):
            raise RuntimeError("Bag footprint extends outside the box")
    except RuntimeError as exc:
        return index, f"{motion.stage}: {exc}"
    with TemporaryDirectory(dir=output) as directory:
        tmp = Path(directory)/final.name
        arrays = {key: np.concatenate((prefix[key], np.asarray(values)))
                  for key, values in zip(prefix, zip(*rows), strict=True)}
        np.savez_compressed(tmp, **arrays, lift=lift, pickup_frames=len(pickup["qpos"]))
        tmp.replace(final)
    return index, None


def varied_episode(template, index, rng):
    # Shift columns independently across the tray and vary the target fold angle.
    shift = rng.uniform(-.016, .016, 3)
    shift[1] = rng.uniform(-.024, .024)
    shift[0] = max(shift[0], shift[1]-.008)
    shift[2] = min(shift[2], shift[1]+.008)
    positions = {
        name: [p[0], p[1]+shift[i % 3], p[2]]
        for i, name in enumerate(template["slots"]) if name is not None
        for p in [template["positions"][name]]
    }
    target = template["target"]
    x, y, z = positions[target]
    positions[target] = [x + rng.uniform(-.010, .010), y, z]
    return dict(template, positions=positions, yaw_deg={target: rng.uniform(-10., 10.)},
                episode_id=index, layout_id=index, align_above=True)


def rear_approach_clear(episode):
    if episode.get("row") != "back":
        return True
    positions = episode["positions"]
    target = episode["target"]
    # A low mochi may remain in front of a bread bag; physics still checks for contact.
    return all(
        abs(positions[name][1]-positions[target][1])
        >= (ITEM_WIDTH[name.split("_")[0]]+ITEM_WIDTH[target.split("_")[0]])/2
        for name in episode["slots"][:3]
        if name and (name.startswith("bread") or target.startswith("mochi"))
    )


def collect_varied(job):
    destination, index, column, templates, seed, watch, limit = job
    folder = destination/"replays"/str(index)
    marker = folder/"episode.json"
    if marker.exists() and (folder/f"{index}.npz").exists():
        previous = json.loads(marker.read_text())
        if not rear_approach_clear(previous):
            raise ValueError(f"Recorded episode {index} has a blocked rear approach")
        return previous
    model, home = load_physics(destination if templates[0].get("box_shift_right") else SOURCE)
    rng = np.random.default_rng([seed,index])
    watch = watch and multiprocessing.current_process().name.endswith("-1")
    try_number = 0
    reasons = Counter()
    while limit is None or try_number < limit:
        episode = varied_episode(templates[int(rng.integers(len(templates)))], index, rng)
        if not rear_approach_clear(episode):
            continue
        lateral = contacts = detours = 0
        for _ in range(18 if limit is None else min(18, limit-try_number)):
            if not lateral:
                adjustment = rng.uniform([-.022,-.018,-.013], [.012,.018,.009])
            try_number += 1

            def observer(stage):
                if not watch:
                    return None
                start = time.monotonic()
                def show(qpos, frame, current_stage=stage):
                    time.sleep(max(0., start + frame/FPS - time.monotonic()))
                    snapshot = dict(time=time.time(), episode=index, target=episode["target"], hand="right",
                                    column=column, row=episode.get("row","front"), stage=current_stage, attempt=try_number, frame=frame, qpos=qpos.tolist())
                    tmp = destination/"live.tmp"
                    tmp.write_text(json.dumps(snapshot))
                    tmp.replace(destination/"live.json")
                return show

            result = attempt(model, home, episode, adjustment, observer("파지"), lateral)
            if isinstance(result, str):
                reasons[result.split(":")[0]] += 1
                lateral = next_route(episode, result, lateral, contacts, detours)
                detours = detours + 1 if lateral else 0
                contacts += int(result.startswith(("blocked approach:", "distractor contact:")))
                continue
            folder.mkdir(parents=True, exist_ok=True)
            tmp = marker.with_suffix(".tmp")
            tmp.write_text(json.dumps(episode))
            tmp.replace(marker)
            index, error = extend(episode, result, destination, observer("상자에 담기"))
            if error is None:
                print(f"saved {index} {episode.get('row', 'front')} {column} after {try_number} attempts {dict(reasons)}", flush=True)
                return episode
            reasons[error.split(":")[0]] += 1
            if watch or reasons[error.split(":")[0]] <= 2:
                print(f"retry {index} {try_number} {error}", flush=True)
            lateral = detours = 0
    print(f"pilot {index} exhausted {try_number} attempts {dict(reasons)}", flush=True)
    return None


def collect_varied_batch(candidates, count, seed, workers, rows, limit, watch):
    destination = ROOT/f"run/right_bread_packing_{rows}_{count}_shift6cm_seed{seed}"
    prepare_packing_model(destination, BOX_SHIFT_RIGHT)
    candidates = [dict(e, box_shift_right=BOX_SHIFT_RIGHT) for e in candidates]
    conditions = sorted({(e["row"], e["column"]) for e in candidates}, reverse=True)
    templates = {key: [e for e in candidates if (e["row"], e["column"]) == key and rear_approach_clear(e)]
                 for key in conditions}
    if any(not group for group in templates.values()):
        raise ValueError("No clear tray layout available for one of the requested conditions")
    jobs = [(destination, i, key[1], templates[key], seed, watch, limit)
            for i in range(1,count+1) for key in [conditions[(i-1)%len(conditions)]]]
    with ProcessPoolExecutor(workers, mp_context=multiprocessing.get_context("spawn")) as pool:
        episodes = list(pool.map(collect_varied,jobs))
    episodes = [e for e in episodes if e is not None]
    (destination/"plan.json").write_text(json.dumps(episodes, indent=2)+"\n")
    print(f"Saved {len(episodes)}/{count} episodes in {destination}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, help="Collect this many varied successful episodes")
    parser.add_argument("--pilot", type=int, help="Attempt this many seeded random targets")
    parser.add_argument("--rows", choices=("front", "both"), default="front")
    parser.add_argument("--limit-attempts", type=int, help="Bound each slot for a smoke test")
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--watch", action="store_true", help="Run one worker at simulation time for live viewing")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    if args.workers < 1 or (args.limit_attempts is not None and args.limit_attempts < 1):
        parser.error("--workers and --limit-attempts must be positive")
    plan = plan_episodes(args.seed) if args.count is not None else json.loads((SOURCE/"plan.json").read_text())
    candidates = [dict(e, instruction=INSTRUCTION, row="front") for e in plan
                  if e["hand"] == "right" and e["target_kind"] == "bread"]
    if args.count is not None:
        if args.count < 1 or args.pilot is not None:
            parser.error("--count must be positive and cannot be combined with --pilot")
        if args.rows == "both":
            layouts = {e["layout_id"]: e for e in plan}
            for e in layouts.values():
                for slot, column in ((4, "center"), (5, "right")):
                    target = e["slots"][slot]
                    if target and target.startswith("bread") and sum(
                        name.startswith("bread") for name in e["positions"]
                    ) >= 2:
                        candidates.append(dict(e, hand="right", target=target, target_kind="bread",
                                               column=column, row="back", instruction=INSTRUCTION))
        collect_varied_batch(candidates, args.count, args.seed, args.workers, args.rows, args.limit_attempts, args.watch)
        return
    order = np.random.default_rng(args.seed).permutation(len(candidates))
    candidates = [candidates[i] for i in order[:args.pilot]]
    DESTINATION.mkdir(exist_ok=True)
    accepted = set()
    failures = Counter()
    with ProcessPoolExecutor(args.workers) as pool:
        for index, error in pool.map(extend, candidates):
            if error is None:
                accepted.add(index)
            else:
                failures[error.split(":")[0]] += 1
            print(index, error or "packed", flush=True)
    plan_path = DESTINATION/("pilot_plan.json" if args.pilot else "plan.json")
    plan_path.write_text(json.dumps([
        e for e in candidates if e["episode_id"] in accepted
    ], indent=2)+"\n")
    print(f"Saved {len(accepted)} of {len(candidates)} attempts", failures)


if __name__ == "__main__":
    main()
