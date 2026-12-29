"""Run a tray skill from a reproducible perturbed pose, optionally recording the take."""
import argparse
from contextlib import nullcontext
import json
import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.signal import savgol_filter

from robosimstudio_real2sim_agent.scenefile import run_scene_file


def motion_metrics(path, hz):
    duration = len(path)/hz
    window = max(5, round(.15*hz) | 1)
    length, jerk = None, None
    if len(path) >= window:
        length = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
        derivative = savgol_filter(path, window, 3, deriv=3, delta=1/hz, axis=0)
        if length > 0:
            jerk = float(np.sqrt(duration**5*np.sum(derivative**2)/hz)/length)
    return dict(duration_s=duration, wrist_path_m=length, dimensionless_jerk=jerk)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("skill", choices=("mochi", "bread", "pack"))
    parser.add_argument("offset", type=float, nargs=3, help="Target x/y offsets in meters and yaw in degrees")
    parser.add_argument("--seed", default="2")
    parser.add_argument("--box-shift", type=float, default=0.)
    parser.add_argument("--video", type=Path)
    parser.add_argument("--transfer-only", action="store_true", help="Record only the above-tray/box transfer moves")
    parser.add_argument("--carry-only", action="store_true", help="Record from initial takeoff through transfer")
    parser.add_argument("--carry-trace", type=Path, help="Save world-space wrist and package samples for each carry")
    parser.add_argument("--trajectory", type=Path, help="Save verified actuator targets and measured joints as NPZ")
    parser.add_argument("--expect-success", action="store_true")
    args = parser.parse_args()
    if (args.transfer_only or args.carry_only or args.carry_trace) and args.skill != "pack":
        parser.error("Transfer and carry recording require the pack skill")
    if args.carry_only and args.transfer_only:
        parser.error("Choose either --carry-only or --transfer-only")
    os.environ.update(TRAY_MODE="packing", TRAY_BOX="classic", TRAY_SEED=args.seed,
                      TRAY_BOX_SHIFT_RIGHT=str(args.box_shift))
    loaded = run_scene_file(args.scene.resolve())
    sim, ns = loaded.sim, loaded.ns
    solver = sim.pipeline.solver
    model, data = solver.mj_model, solver.mj_data
    names = list(ns["positions"])
    target = names[0] if args.skill == "pack" else next(name for name in names if name.startswith(args.skill))
    dx, dy, yaw = args.offset
    solver.update_data_interval = 0
    solver._update_mjc_data(data, sim.model, sim.state)
    address = model.jnt_qposadr[model.body(target).jntadr[0]]
    data.qpos[address:address+2] += [dx, dy]
    original = Rotation.from_quat(data.qpos[address+3:address+7], scalar_first=True)
    data.qpos[address+3:address+7] = (Rotation.from_euler("z", yaw, degrees=True) * original).as_quat(scalar_first=True)
    data.qacc_warmstart[:] = 0
    mujoco.mj_forward(model, data)
    solver._update_newton_state(sim.model, sim.state, data, sim.state)
    for _ in range(round(.35 * sim.pipeline.control_hz)):
        sim.step_teleop()
    mujoco.mj_forward(model, data)
    if args.trajectory:
        state_type = mujoco.mjtState.mjSTATE_INTEGRATION
        initial_state = np.empty(mujoco.mj_stateSize(model, state_type))
        mujoco.mj_getState(model, data, initial_state, state_type)
    from robosimstudio.solvers.motion.gripper import Gripper
    from deux_robot import SOURCE_HAND_OPEN
    arm = np.arange(15, 22)
    fingers = np.arange(22, 29)
    gripper = Gripper(sim.model, fingers, open_q=SOURCE_HAND_OPEN["right"])
    panel = SimpleNamespace(ik=SimpleNamespace(arm_dofs=arm, ee_pose=lambda _: (None, None)),
                            gripper=gripper, aim=lambda *_, **__: None, suspended=False)
    session = SimpleNamespace(arms={"right": panel})
    contacts = ns["hand_contacts"]
    if args.skill == "pack":
        routine = ns["packing_guide"](sim, session)
    else:
        routine = ns["lift"](sim, session, target, contacts)
    start = data.body(target).xpos.copy()
    poses, wrist_path = [], []
    wrist = data.body("deux_right_arm_hand")
    error = None
    hz = sim.pipeline.control_hz
    every = max(1, round(hz / 25))
    transfers = []
    carries = {}
    carry_metrics = []
    track_carry = args.carry_only or args.carry_trace
    objects = {name: data.body(name) for name in names}
    object_path = []
    actions, joint_positions = [], []
    actuator_joints = model.actuator_trnid[:, 0]
    actuator_coords = model.jnt_qposadr[actuator_joints]
    from packing import PackingMotion
    transfer = getattr(PackingMotion, "transfer", None)
    if (args.transfer_only or track_carry) and transfer is None:
        parser.error("This scene does not expose the transfer phase")

    def track_transfer(motion, point, orientation, path, mochi, check, **kwargs):
        wrist_samples = []
        target_names = contacts(sim)["right"] if track_carry else []
        begin = len(wrist_path)
        try:
            for i, control in enumerate(transfer(motion, point, orientation, path, mochi, check, **kwargs)):
                if args.video and args.transfer_only and i % every == 0:
                    poses.append(sim.state.body_q.numpy())
                yield control
                wrist_samples.append(wrist.xpos.copy())
        finally:
            transfers.append(dict(kind="mochi" if mochi else "bread", arc=kwargs.get("lift_arc", False),
                                  **motion_metrics(wrist_samples, hz)))
            if len(target_names) == 1 and len(wrist_path) > begin:
                name = target_names[0]
                previous = carries.get(name, (0, 0))
                if previous[1] == 0:
                    heights = np.asarray(object_path)[:begin+1, names.index(name), 2]
                    near_surface = np.flatnonzero(heights <= heights[0]+.012)
                    carries[name] = (int(near_surface[-1]) if near_surface.size else 0, len(wrist_path))
                else:
                    carries[name] = (previous[0], len(wrist_path))

    try:
        tracker = patch.object(PackingMotion, "transfer", track_transfer) if transfer else nullcontext()
        with tracker:
            for frame, _ in enumerate(routine):
                if args.video and not args.transfer_only and frame % every == 0:
                    poses.append(sim.state.body_q.numpy())
                sim.step_teleop()
                wrist_path.append(wrist.xpos.copy())
                if args.trajectory:
                    actions.append(data.ctrl.copy())
                    joint_positions.append(data.qpos[actuator_coords].copy())
                if track_carry:
                    object_path.append([body.xpos.copy() for body in objects.values()])
    except RuntimeError as exc:
        error = str(exc)
    finally:
        routine.close()
    mujoco.mj_forward(model, data)
    lift = float(data.body(target).xpos[2] - start[2])
    if args.skill == "pack":
        floor = next(i for i in range(model.ngeom) if model.geom(i).name.startswith("bakery_box_floor_"))
        packed = {model.body(model.geom_bodyid[g]).name for c in data.contact if floor in c.geom
                  for g in c.geom if g != floor and c.dist <= .001} & set(names)
        success = packed == set(names) and not any(contacts(sim).values()) and error is None
    else:
        packed = set()
        success = lift >= .08 and contacts(sim) == {"left": [], "right": [target]} and error is None
    traces = {}
    for name, (a, b) in carries.items():
        package = np.asarray(object_path)[a:b, names.index(name)]
        wrist_xyz = np.asarray(wrist_path)[a:b]
        horizontal = np.linalg.norm(package[:, :2] - package[0, :2], axis=1)
        peak_z = package[:, 2].max()
        near_high, = np.flatnonzero(package[:, 2] >= package[0, 2]+.9*(peak_z-package[0, 2]))[:1]
        carry_metrics.append(dict(target=name, video_frames=(b+every-1)//every-a//every,
                                  rise_m=float(peak_z-package[0, 2]),
                                  horizontal_at_90pct_rise_m=float(horizontal[near_high]),
                                  **motion_metrics(wrist_xyz, hz)))
        traces[f"{name}_package"] = package
        traces[f"{name}_wrist"] = wrist_xyz
    if args.carry_trace:
        args.carry_trace.parent.mkdir(parents=True, exist_ok=True)
        np.savez(args.carry_trace, **traces, hz=hz)
    if args.trajectory and success:
        args.trajectory.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(args.trajectory, action=actions, position=joint_positions, hz=hz,
                            joint_names=[model.joint(j).name for j in actuator_joints], initial_state=initial_state,
                            body_names=[model.body(i).name for i in range(model.nbody)],
                            scene_config=json.dumps(dict(seed=args.seed, box_shift=args.box_shift, skill=args.skill)))
    print(json.dumps(dict(skill=args.skill, offset=args.offset, seed=args.seed, target=target,
                          success=success, lift_m=lift, packed=sorted(packed), error=error,
                          transfers=transfers, carries=carry_metrics, **motion_metrics(wrist_path, hz))), flush=True)
    if args.video:
        from robosimstudio.core.render.video import VideoWriter
        from robosimstudio_real2sim_agent.stills import to_uint8

        if args.carry_only:
            poses = [pose for a, b in carries.values() for pose in poses[a//every:(b+every-1)//every]]
        final_pose = poses[-1] if (args.transfer_only or args.carry_only) and poses else sim.state.body_q.numpy()
        spec = sim._camera_for("packing").scaled(800, 500)
        renderer = sim.make_renderer("tiled", cameras=[spec], channels=["rgb"])
        args.video.parent.mkdir(parents=True, exist_ok=True)
        fps = round(sim.pipeline.control_hz / every)
        writer = VideoWriter(args.video, fps=fps, preset="veryfast", threads=2)
        try:
            for pose in poses + [final_pose] * fps:
                sim.state.body_q.assign(pose)
                frame = renderer.render(sim.state)[spec.name]["rgb"]
                writer.append(to_uint8(frame[..., :3]))
        finally:
            writer.close()
            renderer.close()
    sim.close()
    if args.expect_success:
        assert success, error


if __name__ == "__main__":
    main()
