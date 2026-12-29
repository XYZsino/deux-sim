"""Record the same live packing take from four cameras and compose a contact sheet video."""
import argparse
import ast
import os
from contextlib import ExitStack
from pathlib import Path
import subprocess
import time

import numpy as np

CAMERAS = (
    ("packing", "Packing overview"),
    ("zed2i_left", "ZED 2i - left"),
    ("left_wrist_rgb", "Left wrist"),
    ("right_wrist_rgb", "Right wrist"),
)
ROOT = Path(__file__).resolve().parent


def capture(sim, session, routine, directory):
    """Sample camera-independent body poses without rendering on the live loop."""
    every = 5
    frames = []
    action = routine(sim, session=session)
    count = 0
    try:
        while True:
            if count % every == 0:
                sim.sync()
                frames.append(sim.state.body_q.numpy())
            next(action)
            count += 1
            yield
    except StopIteration as finished:
        if count % every:
            sim.sync()
            frames.append(sim.state.body_q.numpy())
        np.savez(Path(directory)/"poses.npz", body_q=np.asarray(frames),
                 labels=np.asarray(sim.model.body_label),
                 fps=round(sim.pipeline.control_hz/every),
                 seed=os.environ.get("TRAY_SEED", ""),
                 mode=os.environ.get("TRAY_MODE", "packing"),
                 episode=os.environ.get("TRAY_EPISODE", "1"),
                 collection_seed=os.environ.get("TRAY_COLLECTION_SEED", "0"))
        return finished.value
    finally:
        action.close()


def render_take(directory, names=None, *, sim=None):
    """Render the saved poses in a separate process from the live scene."""
    from dataclasses import replace

    from robosimstudio_real2sim_agent.scenefile import run_scene_file
    from robosimstudio.core.render.video import VideoWriter
    from robosimstudio_real2sim_agent.stills import to_uint8

    with np.load(directory/"poses.npz") as saved:
        poses, labels = saved["body_q"], saved["labels"]
        fps, seed = int(saved["fps"]), str(saved["seed"])
        mode = str(saved["mode"]) if "mode" in saved else "packing"
        if mode == "collection":
            os.environ.update(TRAY_EPISODE=str(saved["episode"]), TRAY_COLLECTION_SEED=str(saved["collection_seed"]))
    if not seed and mode != "collection":
        raise RuntimeError("A fixed tray seed is needed to rebuild the recorded scene")
    with ExitStack() as stack:
        if sim is None:
            os.environ.update(TRAY_SEED=seed, TRAY_MODE=mode, ROBOSIMSTUDIO_RENDERER="tiled")
            sim = run_scene_file(ROOT/"scene.py").sim
            stack.callback(sim.close)
        if tuple(labels) != tuple(sim.model.body_label):
            raise RuntimeError("Replay scene bodies differ from the recorded scene")
        if names is None:
            specs = [sim._camera_for(name) for name, _ in CAMERAS]
            # Pad the vertical field of view rather than stretching the wide overview.
            specs[0] = replace(specs[0].scaled(640, 400), height=480, cy=240.)
        else:
            specs = [sim._camera_for(name).scaled(960, 720) for name in names]
        renderer = sim.make_renderer("tiled", cameras=specs, channels=["rgb"])
        stack.callback(renderer.close)
        writers = {}
        for spec in specs:
            writer = VideoWriter(directory/f"{spec.name}.mp4", fps=fps, preset="veryfast", threads=2)
            stack.callback(writer.close)
            writers[spec.name] = writer
        for frame, pose in enumerate(poses):
            sim.state.body_q.assign(pose)
            frames = renderer.render(sim.state)
            for name, writer in writers.items():
                writer.append(to_uint8(frames[name]["rgb"][..., :3]))
            if frame % 150 == 0:
                print(f"Rendered {frame+1}/{len(poses)} frames", flush=True)


def compose(directory):
    ffmpeg = ["ffmpeg", "-hide_banner", "-loglevel", "error"]
    filters = []
    for i, (name, label) in enumerate(CAMERAS):
        ffmpeg.extend(["-i", str(directory / f"{name}.mp4")])
        filters.append(
            f"[{i}:v]scale=800:600:force_original_aspect_ratio=decrease,"
            "pad=800:600:(ow-iw)/2:(oh-ih)/2:color=0x13171d,setsar=1,"
            f"drawtext=text='{label}':x=18:y=16:fontsize=24:fontcolor=white:"
            f"box=1:boxcolor=0x111820@0.84:boxborderw=8[v{i}]"
        )
    filters.append("[v0][v1][v2][v3]xstack=inputs=4:layout=0_0|800_0|0_600|800_600[out]")
    output = directory / "packing_4view.mp4"
    subprocess.run([*ffmpeg, "-filter_complex_threads", "2", "-filter_complex", ";".join(filters),
                    "-map", "[out]", "-c:v", "libx264", "-preset", "fast", "-crf", "18",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-n", output], check=True)
    return output


def main():
    from robosimstudio_real2sim_agent.wire import request

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--render-only", action="store_true", help="Render an already saved pose sequence")
    parser.add_argument("--view", action="append", help="Render only the named camera from saved poses")
    args = parser.parse_args()
    directory = args.directory.resolve()
    if args.render_only:
        render_take(directory, args.view)
        if args.view:
            for view in args.view:
                print(directory/f"{view}.mp4", flush=True)
        else:
            print(compose(directory), flush=True)
        return
    directory.mkdir(parents=True, exist_ok=False)
    sock = ROOT / "run/ctl.sock"

    initial = request(sock, {"cmd": "status"}, timeout=15)
    if not initial["ok"] or initial.get("playing"):
        raise RuntimeError(f"Live scene unavailable or busy: {initial}")
    subprocess.run([ROOT / "ctl", "reset"], check=True)
    code = f"""
from record_packing import capture
live.start_script(capture(sim, session, routines["오른손 포장 시연 (저장 안 함)" if collection_preview else "오른손으로 빵·떡 담기"], {str(directory)!r}),
                  name="Four-camera packing take", drives_page=True)
"""
    started = request(sock, {"cmd": "eval", "code": code}, timeout=30)
    if not started["ok"]:
        raise RuntimeError(started)
    serial = ast.literal_eval(started["value"])
    deadline = time.monotonic() + 360
    while time.monotonic() < deadline:
        status = request(sock, {"cmd": "status"}, timeout=30)
        result = status.get("last_script", {})
        if result.get("serial") == serial:
            if result.get("how") != "finished":
                raise RuntimeError(status.get("last_error") or result)
            print("Live take saved; rendering four camera tracks", flush=True)
            render_take(directory, args.view)
            print(directory if args.view else compose(directory), flush=True)
            return
        time.sleep(1.)
    raise TimeoutError(f"Recording {serial} did not finish")


if __name__ == "__main__":
    main()
