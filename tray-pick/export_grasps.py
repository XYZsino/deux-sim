"""Render accepted tray pickups and assemble a LeRobot v2.1 dataset."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import multiprocessing
from contextlib import ExitStack
import json
from pathlib import Path
import tempfile

import imageio.v2 as imageio
import mujoco as mj
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from scipy.spatial.transform import Rotation

from collect_episode import CAMERAS, DATA, FPS, VIDEO, ee, export, write_metadata
from collect_grasps import ROOT, build_sim
from collection_views import PROMPT, collection_views


def render_episode(sim, folder, episode, index, task_index, raw, start_frame=0):
    solver = sim.pipeline.solver
    model = solver.mj_model
    data, fk = mj.MjData(model), mj.MjData(model)
    joints = model.actuator_trnid[:, 0]
    names = [model.joint(j).name for j in joints]
    coords = model.jnt_qposadr[joints]
    state = sim.model.state()
    rows, stats = [], {}
    with np.load(raw) as replay, ExitStack() as stack:
        observe = stack.enter_context(collection_views(sim, episode["target"]))
        writers = {}
        for camera in (*CAMERAS, PROMPT):
            key = "observation.images."+camera
            path = folder/VIDEO.format(episode_chunk=0, episode_index=0, video_key=key)
            path.parent.mkdir(parents=True, exist_ok=True)
            writers[camera] = stack.enter_context(imageio.get_writer(
                path, fps=FPS, codec="libx264", ffmpeg_params=["-threads", "1", "-preset", "ultrafast", "-crf", "17"]))
            stats[key] = [np.full(3, np.inf), np.full(3, -np.inf), np.zeros(3), np.zeros(3)]
        actions = replay["action"]
        for t, (q, v, action) in enumerate(zip(replay["qpos"], replay["qvel"], actions, strict=True)):
            data.qpos[:] = q
            data.qvel[:] = v
            mj.mj_forward(model, data)
            fk.qpos[:] = q
            fk.qpos[coords] = action
            mj.mj_kinematics(model, fk)
            row = dict(action=action, timestamp=t/FPS, frame_index=t, episode_index=index,
                       index=start_frame+t, task_index=task_index)
            row["observation.state"] = q[coords]
            for side in ("left", "right"):
                for group, source in (("action", fk), ("observation", data)):
                    pose = ee(source, side)
                    key = f"{group}.ee_{side}_base"
                    row[key] = pose

            rows.append(row)
            solver._update_newton_state(sim.model, state, data, state)
            views, box = observe(state)
            for name, pixels in views.items():
                writers[name].append_data(pixels)
                sample = pixels[::8, ::8].reshape(-1, 3)/255.
                sums = stats["observation.images."+name]
                sums[0] = np.minimum(sums[0], sample.min(axis=0))
                sums[1] = np.maximum(sums[1], sample.max(axis=0))
                sums[2] += sample.mean(axis=0)
                sums[3] += np.square(sample).mean(axis=0)
        meta = dict(episode_index=index, tasks=[episode["instruction"]], length=len(rows),
                    side=episode["hand"], target=episode["target"], layout_id=episode["layout_id"],
                    episode_id=episode["episode_id"], lift_m=float(replay["lift"].ravel()[-1]),
                    bbox_xyxy_inclusive=box, success=True)
    features, _, summary = export(folder, rows, names, dict(meta, episode_index=0), stats)
    write_metadata(folder, meta["tasks"], [(features, meta, dict(summary, episode_index=index))])
    path = folder/DATA.format(episode_chunk=0, episode_index=0)
    table = pq.read_table(path)
    info_path = folder/"meta/info.json"
    info = json.loads(info_path.read_text())
    stats_path = folder/"meta/episodes_stats.jsonl"
    summary = json.loads(stats_path.read_text())
    for key in list(table.column_names):
        if ".ee_" not in key:
            continue
        poses = np.array(table[key].to_pylist())
        rotations = Rotation.from_quat(poses[:, 3:]).as_matrix()[:, :, :2]
        values = np.c_[poses[:, :3], rotations.reshape(-1, 6)].astype("float32")
        feature = key+"_rot6d"
        table = table.append_column(feature, pa.FixedSizeListArray.from_arrays(pa.array(values.ravel()), 9))
        info["features"][feature] = dict(dtype="float32", shape=[9], names=[
            "x", "y", "z", "r00", "r01", "r10", "r11", "r20", "r21"])
        summary["stats"][feature] = {op: getattr(values, op)(axis=0).tolist()
                                     for op in ("min", "max", "mean", "std")}
        summary["stats"][feature]["count"] = [len(rows)]
    pq.write_table(table, path)
    info_path.write_text(json.dumps(info))
    stats_path.write_text(json.dumps(summary))


def modality(names):
    mapping = {"video": {k: {"original_key": "observation.images."+k} for k in (*CAMERAS, PROMPT)},
               "annotation": {"human.task_description": {"original_key": "task_index"}}}
    mapping["video"][PROMPT]["first_frame_only"] = True
    for group, source, raw in (("action", "action", "action"), ("state", "observation", "observation.state")):
        mapping[group] = {}
        for side in ("left", "right"):
            offset = names.index(f"deux_arm_{side[0]}_joint1")
            if group == "state":
                mapping[group][side+"_arm"] = dict(original_key=raw, start=offset, end=offset+7)
            mapping[group][side+"_hand"] = dict(original_key=raw, start=offset+7, end=offset+14)
            mapping[group][side+"_eef"] = dict(original_key=f"{source}.ee_{side}_base_rot6d", start=0, end=9)
    return mapping


def assemble(root, plan, tasks):
    meta = root/"meta"
    records = [json.loads((meta/f"{i}.json").read_text()) for i in range(len(plan))]
    info = records[0]["info"]
    n = len(plan)
    info.update(total_episodes=n, total_frames=sum(r["episode"]["length"] for r in records),
                total_chunks=(n+999)//1000, total_tasks=len(tasks), total_videos=4*n, splits={"train":f"0:{n}"})
    for file, rows in (("tasks", [dict(task_index=i, task=t) for i,t in enumerate(tasks)]),
                       ("episodes", [r["episode"] for r in records]),
                       ("episodes_stats", [r["stats"] for r in records])):
        (meta/f"{file}.jsonl").write_text("".join(json.dumps(row)+"\n" for row in rows))
    (meta/"modality.json").write_text(json.dumps(modality(info["features"]["action"]["names"])))
    (meta/"info.json").write_text(json.dumps(info))


@lru_cache(maxsize=1)
def render_sim(box_shift_right):
    return build_sim(box_shift_right)


def export_episode(job):
    root, episode, i, task_index, raw, start_frame = job
    marker = root/"meta"/f"{i}.json"
    if marker.exists():
        return
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        stage = Path(tmp)
        render_episode(render_sim(episode.get("box_shift_right", 0.)), stage, episode, i, task_index, raw, start_frame)
        def read(name):
            return json.loads((stage/"meta"/name).read_text())
        record = dict(info=read("info.json"), episode=read("episodes.jsonl"), stats=read("episodes_stats.jsonl"))
        record["stats"]["episode_index"] = i
        for key in (*CAMERAS, PROMPT, None):
            pattern = VIDEO if key else DATA
            fields = {"video_key": "observation.images."+str(key)}
            dest = root/pattern.format(episode_chunk=i//1000, episode_index=i, **fields)
            dest.parent.mkdir(exist_ok=True, parents=True)
            (stage/pattern.format(episode_chunk=0, episode_index=0, **fields)).replace(dest)
        (stage/"done").write_text(json.dumps(record))
        (stage/"done").replace(marker)
        print("verified", i+1, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--pilot", action="store_true")
    parser.add_argument("--packing", action="store_true", help="Export accepted bread boxing episodes")
    parser.add_argument("--packing-source", type=Path, help="Packing collection folder to export")
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be positive")
    packing = args.packing or args.packing_source is not None
    if packing:
        from collect_bread_packing import DESTINATION
        source = args.packing_source or DESTINATION
        plan_file = "pilot_plan.json" if args.pilot else "plan.json"
    else:
        source = ROOT/f"run/pick_fixed_wrist_seed{args.seed}"
        plan_file = "plan.json"
    plan = json.loads((source/plan_file).read_text())
    if args.pilot and not packing:
        plan = plan[:8]
    if not plan:
        raise SystemExit("No accepted episodes to export")
    root = source/("pilot" if args.pilot else "dataset")
    (root/"meta").mkdir(exist_ok=True, parents=True)
    # Preserve task indices assigned before the object names changed.
    tasks = list(dict.fromkeys(e["instruction"] for e in sorted(
        plan, key=lambda e: (e["target_kind"] != "mochi", e["hand"])
    )))
    jobs = []
    start_frame = 0
    for i, episode in enumerate(plan):
        folder = source/"replays"/str(episode["layout_id"])
        raw = folder/f'{episode["episode_id"]}.npz'
        if not raw.is_file() or (not packing and not (folder/"complete.json").exists()):
            raise SystemExit(f"Missing accepted trajectory for episode {episode['episode_id']}")
        jobs.append((root, episode, i, tasks.index(episode["instruction"]), raw, start_frame))
        with np.load(raw) as trajectory:
            start_frame += len(trajectory["action"])
    if args.workers == 1:
        for job in jobs:
            export_episode(job)
    else:
        with ProcessPoolExecutor(args.workers, mp_context=multiprocessing.get_context("spawn")) as pool:
            for _ in pool.map(export_episode, jobs):
                pass
    assemble(root, plan, tasks)


if __name__ == "__main__":
    main()
