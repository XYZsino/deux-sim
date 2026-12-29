"""Replay packaged layouts and export a synchronized LeRobot v2.1 dataset."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
from dataclasses import replace
import json
import multiprocessing
from pathlib import Path
import subprocess
import tempfile

import mujoco
from camera_models import rgb_render_spec, sensor_rgb
import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial.transform import Rotation

from ros2.deux_sim_io import CAMERAS

ROOT = Path(__file__).resolve().parent

FPS = 30
DATA = "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet"
VIDEO = "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4"
POSE = ["x", "y", "z", "qx", "qy", "qz", "qw"]


def ee(data, side):
    base = data.body("deux_base_link")
    wrist = data.body(f"deux_{side}_arm_hand")
    inv = base.xmat.reshape(3, 3).T
    return np.r_[inv @ (wrist.xpos - base.xpos),
                 Rotation.from_matrix(inv @ wrist.xmat.reshape(3, 3)).as_quat()]


def open_layout(folder, stack):
    from scene import restore_layout, scene

    meta = json.loads((folder / "meta.json").read_text())
    names = meta["joint_names"]
    scene.physics = replace(scene.physics, control_hz=FPS, substeps=16)
    sim = scene.build(control_mode="joint_position")
    stack.callback(sim.close)
    solver = sim.pipeline.solver
    model, data = solver.mj_model, solver.mj_data
    expected = [model.joint(i).name for i in model.actuator_trnid[:, 0]]
    if names != expected or len(names) != 40:
        raise ValueError("Replay joint order differs from live actuators")
    slots = [sim.model.joint_label.index("deux/" + n.removeprefix("deux_")) for n in names]
    dofs = sim.model.joint_qd_start.numpy()[slots]
    coords = model.jnt_qposadr[model.actuator_trnid[:, 0]]
    with np.load(folder / "steps.npz") as steps:
        actions = steps["action"]
    restore_layout(folder, model, data)
    data.ctrl[:] = actions[0]
    data.qacc_warmstart[:] = 0
    mujoco.mj_forward(model, data)
    solver._update_newton_state(sim.model, sim.state, data, sim.state)
    solver.update_data_interval = 0
    cameras, rigs, ids = policy_cameras(sim, meta["target"], stack)
    return sim, meta, actions, coords, dofs, cameras, rigs, ids


def policy_cameras(sim, target, stack):
    cameras = [replace(sim._camera_for(name), channels=("rgb", "depth", "seg") if i == 0 else ("rgb",))
               for i, name in enumerate(CAMERAS)]
    # GL shares a near plane within a rig. Each camera needs its own CAD housing clipped.
    rigs = []
    for camera in cameras:
        rig = sim.make_renderer("gl", cameras=[rgb_render_spec(camera)], msaa=0)
        stack.callback(rig.close)
        rigs.append(rig)
    ids = [i for i, name in sim.scene.handles.segmentation_names().items() if name == target]
    if not ids:
        raise ValueError(f"No segmentation label for {target}")
    return cameras, rigs, ids


def bbox_image(rgb, segmentation, ids, outline="red"):
    prompt = Image.fromarray(rgb)
    y, x = np.nonzero(np.isin(segmentation, ids))
    box = None
    if len(x):
        box = [int(x.min()), int(y.min()), int(x.max()), int(y.max())]
        ImageDraw.Draw(prompt).rectangle(box, outline=outline, width=3)
    return np.asarray(prompt), box


def collect(folder, root, stack, episode_index, task_index, first_frame):
    import imageio.v2 as imageio
    from scene import hand_contacts

    sim, meta, actions, coords, dofs, cameras, rigs, ids = open_layout(folder, stack)
    model, data = sim.pipeline.solver.mj_model, sim.pipeline.solver.mj_data
    names, target, side = meta["joint_names"], meta["target"], meta["side"]
    start_z = data.body(target).xpos[2]
    writers = {}
    stats = {}
    rows = []
    fk = mujoco.MjData(model)
    ctrl = sim.pipeline.control.joint_target_q
    values = ctrl.numpy()
    frame_count = (len(actions) * FPS + meta["hz"] - 1) // meta["hz"]
    with ExitStack() as videos:
        for i in range(frame_count):
            values[dofs] = actions[i * meta["hz"] // FPS]
            ctrl.assign(values)
            action = ctrl.numpy()[dofs]
            fk.qpos[:] = data.qpos
            fk.qpos[coords] = action
            mujoco.mj_kinematics(model, fk)
            mujoco.mj_kinematics(model, data)
            row = {"action": action, "observation.state": data.qpos[coords].copy(),
                   "timestamp": sim.time, "index": first_frame+i, "frame_index": i,
                   "episode_index": episode_index, "task_index": task_index}
            for hand in ("left", "right"):
                row[f"action.ee_{hand}_base"] = ee(fk, hand)
                row[f"observation.ee_{hand}_base"] = ee(data, hand)
            rows.append(row)
            frames = {cam.name: rig.render(sim.state)[cam.name] for cam, rig in zip(cameras, rigs)}
            images = {cam.name: sensor_rgb(cam, frames[cam.name]["rgb"][..., :3]) for cam in cameras}
            front = frames[CAMERAS[0]]
            depth = np.nan_to_num(front["depth"], nan=0, posinf=0, neginf=0)
            gray = np.rint(np.clip(depth / 5, 0, 1) * 255).astype(np.uint8)
            images["zed2i_left_depth"] = np.repeat(gray[..., None], 3, axis=2)
            images["zed2i_left_bbox_prompt"], box = bbox_image(images[CAMERAS[0]], front["seg"], ids)
            if i == 0:
                if box is None:
                    raise ValueError(f"Target {target} invisible in first frame")
                first_box = box
            for name, pixels in images.items():
                key = "observation.images." + name
                if pixels.shape != (480, 640, 3) or pixels.dtype != np.uint8:
                    raise ValueError(f"Invalid frame for {key}")
                if key not in writers:
                    path = root / VIDEO.format(episode_chunk=episode_index//1000, episode_index=episode_index,
                                               video_key=key)
                    path.parent.mkdir(parents=True, exist_ok=True)
                    writers[key] = videos.enter_context(imageio.get_writer(path, fps=FPS, codec="libx264",
                                                                          ffmpeg_params=["-threads", "1"]))
                    stats[key] = [np.full(3, np.inf), np.full(3, -np.inf), np.zeros(3), np.zeros(3)]
                writers[key].append_data(pixels)
                sample = pixels[::8, ::8].reshape(-1, 3) / 255.
                sums = stats[key]
                sums[0] = np.minimum(sums[0], sample.min(axis=0))
                sums[1] = np.maximum(sums[1], sample.max(axis=0))
                sums[2] += sample.mean(axis=0)
                sums[3] += np.square(sample).mean(axis=0)
            sim.step_teleop()
    lift = float(data.body(target).xpos[2] - start_z)
    episode = dict(episode_index=episode_index, tasks=[meta["instruction"]], length=len(rows), side=side,
                   target=target, layout=meta["layout"], lift_m=lift, bbox_xyxy_inclusive=first_box,
                   success=bool(lift > .045 and target in hand_contacts(sim)[side]))
    return rows, names, episode, stats


def export(root, rows, names, episode, images):
    import pyarrow as pa
    import pyarrow.parquet as pq

    n = len(rows)
    index = episode["episode_index"]
    features, columns, stats = {}, {}, {}
    for key in rows[0]:
        a = np.asarray([row[key] for row in rows])
        labels = names if key in ("action", "observation.state") else POSE if a.ndim == 2 else None
        if labels:
            a = a.astype("float32")
            columns[key] = pa.FixedSizeListArray.from_arrays(pa.array(a.ravel()), len(labels))
        else:
            columns[key] = pa.array(a)
        if not np.isfinite(a).all():
            raise ValueError(f"Nonfinite {key}")
        if labels == POSE:
            np.testing.assert_allclose(np.linalg.norm(a[:, 3:], axis=1), 1, atol=1e-5)
        features[key] = dict(dtype=str(a.dtype), shape=[len(labels) if labels else 1], names=labels)
        stats[key] = {op: np.atleast_1d(getattr(a, op)(axis=0)).tolist() for op in ("min", "max", "mean", "std")}
        stats[key]["count"] = [n]
    np.testing.assert_allclose(columns["timestamp"].to_numpy(), np.arange(n) / FPS, atol=1e-7)
    for key, (low, high, total, squares) in images.items():
        path = root / VIDEO.format(episode_chunk=index//1000, episode_index=index, video_key=key)
        result = subprocess.check_output(["ffprobe", "-v", "error", "-count_frames", "-show_entries",
            "stream=nb_read_frames,width,height,r_frame_rate", "-of", "json", str(path)])
        stream, = json.loads(result)["streams"]
        if (int(stream["nb_read_frames"]), stream["width"], stream["height"], stream["r_frame_rate"]) != (n, 640, 480, "30/1"):
            raise ValueError(f"Video alignment failed for {key}")
        features[key] = dict(dtype="video", shape=[480, 640, 3], names=["height", "width", "channel"],
                             info={"video.fps": FPS, "video.codec": "h264", "video.pix_fmt": "yuv420p"})
        mean = total / n
        stats[key] = {k: v.reshape(3, 1, 1).tolist() for k, v in
                      zip(("min", "max", "mean", "std"), (low, high, mean, np.sqrt(np.maximum(0, squares/n - mean**2))))}
        stats[key]["count"] = [n]
    path = root / DATA.format(episode_chunk=index//1000, episode_index=index)
    path.parent.mkdir(parents=True, exist_ok=True)
    pq.write_table(pa.table(columns), path)
    if pq.read_table(path).num_rows != n:
        raise ValueError("Parquet frame count mismatch")
    return features, episode, dict(episode_index=index, stats=stats)


def collect_job(job):
    folder, root, index, task, first_frame, length = job
    with ExitStack() as stack:
        rows, names, episode, images = collect(folder, root, stack, index, task, first_frame)
    if len(rows) != length:
        raise ValueError(f"Frame count changed while collecting {folder}")
    return export(root, rows, names, episode, images)


def write_metadata(root, tasks, records):
    features = records[0][0]
    if any(schema != features for schema, _, _ in records):
        raise ValueError("Episode schemas differ")
    count = len(records)
    video_count = sum(feature["dtype"] == "video" for feature in features.values())
    meta = root / "meta"
    meta.mkdir()
    info = dict(codebase_version="v2.1", robot_type="DEUX", fps=FPS,
                total_frames=sum(episode["length"] for _, episode, _ in records), total_episodes=count,
                total_tasks=len(tasks), total_videos=video_count*count, total_chunks=(count+999)//1000,
                chunks_size=1000, splits={"train": f"0:{count}"},
                features=features, data_path=DATA, video_path=VIDEO)
    for file, values in [("info.json", [info]), ("episodes.jsonl", [episode for _, episode, _ in records]),
                         ("episodes_stats.jsonl", [stats for _, _, stats in records]),
                         ("tasks.jsonl", [dict(task_index=i, task=t) for i, t in enumerate(tasks)])]:
        (meta / file).write_text("".join(json.dumps(value, ensure_ascii=False) + "\n" for value in values))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layouts", nargs="+", help="e.g. layout_1/right_cola, or 'all'")
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be positive")
    packaged = {str(p.parent.relative_to(ROOT / "layouts")): p.parent
                for p in sorted((ROOT / "layouts").glob("*/*/meta.json"))}
    selected = list(packaged) if args.layouts == ["all"] else args.layouts
    if not selected or len(set(selected)) != len(selected) or any(name not in packaged for name in selected):
        parser.error("Choose distinct packaged layouts, or 'all'")
    if args.output.exists():
        parser.error("Choose a new output directory")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output.parent) as tmp:
        root = Path(tmp) / "dataset"
        tasks, jobs, first_frame = {}, [], 0
        for index, name in enumerate(selected):
            folder = packaged[name]
            meta = json.loads((folder / "meta.json").read_text())
            task = tasks.setdefault(meta["instruction"], len(tasks))
            with np.load(folder / "steps.npz") as steps:
                length = (len(steps["action"]) * FPS + meta["hz"] - 1) // meta["hz"]
            jobs.append((folder, root, index, task, first_frame, length))
            first_frame += length
        workers = min(args.workers, len(jobs))
        if workers == 1:
            records = list(map(collect_job, jobs))
        else:
            with ProcessPoolExecutor(workers, mp_context=multiprocessing.get_context("spawn")) as pool:
                records = list(pool.map(collect_job, jobs))
        write_metadata(root, tasks, records)
        root.rename(args.output)
        for _, episode, _ in records:
            print(json.dumps(episode))


if __name__ == "__main__":
    main()
