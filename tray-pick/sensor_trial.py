"""Run the RGB-D + encoder policy against the DEUX simulator, without a physics preview."""
import argparse
from contextlib import ExitStack
from copy import copy
import json
import os
from pathlib import Path
import subprocess
import sys
from time import perf_counter, sleep

import mujoco as mj
import numpy as np
from PIL import Image
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from collect_continuous import BagContacts, assess, scene
from robosimstudio_real2sim_agent.stills import to_uint8
from sensor_skills import check_box, check_release, ground, plan, release_frames
from depth_mapping import build_grid, pick_changed
from tray_perception import localize, recover_bags


def station_model(model):
    """Keep the static fixture and collision assets, clear every package's initial pose."""
    station = copy(model)
    for joint in np.flatnonzero(station.jnt_type == mj.mjtJoint.mjJNT_FREE):
        address = station.jnt_qposadr[joint]
        body = station.jnt_bodyid[joint]
        station.body_pos[body] = 0
        station.body_quat[body] = [1, 0, 0, 0]
        station.qpos0[address:address+7] = station.qpos_spring[address:address+7] = [0, 0, 0, 1, 0, 0, 0]
    return station


def pose_errors(model, initial, estimates):
    """Evaluator only. Match same-kind instances after execution."""
    errors = []
    for kind in ("bread", "mochi"):
        names = [model.body(i).name for i in range(model.nbody) if model.body(i).name.startswith(kind+"_")]
        observed = [p for p in estimates if p["kind"] == kind]
        if not names or not observed:
            continue
        ref = np.array([initial[model.jnt_qposadr[model.body(n).jntadr[0]]:][:7] for n in names])
        distances = np.linalg.norm(ref[:, None, :2]-np.array([p["xyz"][:2] for p in observed]), axis=-1)
        for i, j in zip(*linear_sum_assignment(distances)):
            yaw = Rotation.from_quat(ref[i, 3:], scalar_first=True).as_euler("xyz", degrees=True)[2]
            errors.append(dict(kind=kind, xy_mm=1000*distances[i, j],
                               yaw_error_deg=abs((observed[j]["yaw_deg"]-yaw+180)%360-180)))
    return errors


def trial(args, report):
    output = args.output
    with ExitStack() as stack:
        loaded = scene(dict(seed=args.seed, box_shift=0.))
        sim = loaded.sim
        stack.callback(sim.close)
        solver = sim.pipeline.solver
        model, data = solver.mj_model, solver.mj_data
        for _ in range(18):
            sim.step_teleop()
        sim.sync()
        tray, box = [sim._camera_for(n) for n in ("tray", "packing")]
        renderer = sim.make_renderer("tiled", cameras=[tray, box], channels=["rgb", "depth"])
        stack.callback(renderer.close)
        sample = sim.model.state()

        def capture():
            solver._update_newton_state(sim.model, sample, data, sample)
            return renderer.render(sample)

        initial = data.qpos.copy()
        indices = model.jnt_qposadr[model.actuator_trnid[:, 0]]
        joints = data.qpos[indices].copy()
        report["stage"] = "observe"
        images = capture()
        image = images["tray"]
        box_depth = np.asarray(images["packing"]["depth"]).squeeze().copy()
        rgb = to_uint8(image["rgb"][..., :3])
        depth = np.asarray(image["depth"]).squeeze().copy()
        Image.fromarray(rgb).save(output/"tray.png")
        np.savez_compressed(output/"observation.npz", depth=depth, K=tray.intrinsics,
                            world_camera=tray.world_matrix, joints=joints, box_depth=box_depth,
                            box_K=box.intrinsics, world_box_camera=box.world_matrix)
        report["stage"] = "segment"
        start = perf_counter()
        subprocess.run([args.sam_python, Path(__file__).with_name("sam3_masks.py"),
                        output/"tray.png", args.checkpoint, output/"masks.npz"], check=True)
        report["sam_s"] = perf_counter()-start
        report["stage"] = "localize"
        with np.load(output/"masks.npz") as masks:
            poses = localize(depth, tray.intrinsics, tray.world_matrix, **masks)
        expected_bags = sum(model.body(i).name.startswith("bread_") for i in range(model.nbody))
        poses = recover_bags(depth, tray, poses, expected_bags)
        report["poses"] = poses
        station = station_model(model)
        report["stage"] = "plan"
        estimate, sources = ground(station, joints, poses)
        targets = list(sources)
        monitor = BagContacts(model, data, targets)
        ticks = round(1/(50*model.opt.timestep))
        thumb = model.joint("deux_right_hand_thumb_joint_2").id
        coord = model.jnt_qposadr[thumb]
        actuator, = np.flatnonzero(model.actuator_trnid[:, 0] == thumb)
        checks = report["releases"] = []
        placements = report["placements"] = {}
        issued = []
        started = perf_counter()

        def play(commands, names):
            releases = release_frames(commands[:, actuator], len(names))
            report["stage"] = "execute"
            current = depth
            index = 0
            begin = perf_counter()
            for i, command in enumerate(commands):
                frame = len(issued)
                data.ctrl[:] = command
                issued.append(command)
                for tick in range(ticks):
                    mj.mj_step(model, data)
                    monitor.observe(data, frame*ticks+tick)
                if index < len(names) and i >= releases[index]:
                    target = names[index]
                    if data.qpos[coord] > -.65:
                        current = np.asarray(capture()["tray"]["depth"]).squeeze().copy()
                        check = check_release(current, tray, sources[target])
                        checks.append(dict(target=target, frame=frame, **check))
                        if not check["cleared"]:
                            report["stage"] = "unconfirmed_pick"
                            raise RuntimeError(f"Pickup not confirmed for {target}")
                        index += 1
                        if index < len(names) and pick_changed(depth, current, tray, sources[names[index]]):
                            report.update(stage="pickup_changed", blocked_target=names[index])
                            raise RuntimeError("Next pickup changed")
                    elif i-releases[index] >= 25:
                        report.update(stage="unconfirmed_open", failed_release=dict(target=target, frame=frame))
                        raise RuntimeError("Opening not confirmed")
                if args.realtime:
                    sleep(max(0., begin+(i+1)/50-perf_counter()))
                yield
            if index != len(names):
                raise RuntimeError("Missing release")
            report["stage"] = "plan"
            return current

        error = None
        try:
            if args.schedule == "lookahead":
                from packing_manager import ItemPlanner, PackingDriver, PlannerWorker, execute_items
                planner = ItemPlanner(station, poses, box, box_depth if report["planner"] == "curobo" else None)
                worker = PlannerWorker(item_planner=planner)
                stack.callback(worker.close)
                driver = PackingDriver(worker, lambda: data.qpos[indices], play, sources, tray, depth, report)
                execute_items(driver, output)
            else:
                grid = None
                if report["planner"] == "curobo":
                    report["stage"] = "map"
                    start = perf_counter()
                    grid, report["map"] = build_grid(box_depth, box, station, estimate)
                    report["map"]["seconds"] = perf_counter()-start
                report["stage"] = "plan"
                start = perf_counter()
                commands, goals, _ = plan(station, joints, poses, report["attempts"], depth_grid=grid)
                placements.update(goals)
                report.update(plan_s=perf_counter()-start, first_plan_s=perf_counter()-started, wait_s=0.)
                for _ in play(commands, list(goals)):
                    pass
            report["stage"] = "verify"
        except (ValueError, RuntimeError, TimeoutError) as exc:
            error = exc
        report.update(elapsed_s=perf_counter()-started, execute_s=len(issued)/50)
        if issued:
            np.save(output/"commands.npy", np.asarray(issued))
        for tick in range(round(.4/model.opt.timestep)):
            mj.mj_step(model, data)
            monitor.observe(data, len(issued)*ticks+tick)
        mj.mj_forward(model, data)
        final = capture()["packing"]
        Image.fromarray(to_uint8(final["rgb"][..., :3])).save(output/"final.png")
        heights, occupied = check_box(np.asarray(final["depth"]).squeeze(), box, placements)
        report["box_heights_m"] = heights
        report["sensor_confirmed"] = report["stage"] == "verify" and occupied and len(checks) == len(targets)
        report["evaluation"] = assess(model, data, targets, monitor)
        report["evaluation"]["errors"] = pose_errors(model, initial, poses)
        # Evaluation only. The planner never sees the simulated package orientation.
        report["evaluation"]["mochi_tilt_deg"] = {
            name: float(np.degrees(np.arccos(np.clip(data.body(name).xmat[8], -1, 1))))
            for name in targets if name.startswith("mochi_")
        }
        if error:
            raise error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--schedule", choices=("lookahead", "batch"), default="lookahead")
    parser.add_argument("--realtime", action="store_true", help="Pace commands at 50 Hz for overlap measurements")
    parser.add_argument("--seed", default="0")
    parser.add_argument("--sam-python", default=os.getenv("SAM3_PYTHON", sys.executable))
    parser.add_argument("--checkpoint", required=True, type=Path)
    args = parser.parse_args()
    os.environ.setdefault("TRAY_PLANNER", "curobo")
    os.environ.update(TRAY_BOX="classic", TRAY_BATCH="0")
    args.output.mkdir(parents=True)
    report = dict(seed=args.seed, schedule=args.schedule, realtime=args.realtime, planner=os.environ["TRAY_PLANNER"], attempts=[], stage="setup")
    started = perf_counter()
    try:
        trial(args, report)
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as exc:
        report["error"] = str(exc)
        raise
    finally:
        report["total_s"] = perf_counter()-started
        (args.output/"result.json").write_text(json.dumps(report, indent=2)+"\n")
        print(json.dumps(report), flush=True)


if __name__ == "__main__":
    main()
