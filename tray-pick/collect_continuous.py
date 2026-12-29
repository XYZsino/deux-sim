"""Save a whole-cycle spline and collect open-loop, outcome-filtered tray demonstrations."""
import argparse
from contextlib import ExitStack
from functools import partial
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from scipy.interpolate import BSpline, make_interp_spline
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from robosimstudio_real2sim_agent.scenefile import run_scene_file

ROOT = Path(__file__).resolve().parent
STATE = mj.mjtState.mjSTATE_INTEGRATION


def continuous_path(actions, hz, limits, blend=.08, pause=.14):
    """Use one time basis for arm and fingers across the whole demonstration."""
    still = np.linalg.norm(np.diff(actions, axis=0), axis=1) < .00025
    starts, ends = np.flatnonzero(np.diff(np.r_[False, still, False])).reshape(-1, 2).T
    keep = np.ones(len(actions), dtype=bool)
    for a, b in zip(starts, ends):
        keep[min(a+round(pause*hz), b):b] = False
    reference = actions[keep]
    smoothed = gaussian_filter1d(reference, blend*hz, axis=0, mode="nearest")
    smoothed[[0, -1]] = reference[[0, -1]]
    stride = max(1, round(min(.06, blend)*hz))
    indices = np.unique(np.r_[np.arange(0, len(reference), stride), len(reference)-1])
    if len(indices) < 4:
        raise ValueError("The source actions are too short for a cubic spline")
    spline = make_interp_spline(indices/hz, smoothed[indices], bc_type="clamped")
    # The convex hull of the control points keeps the entire spline within actuator bounds.
    return BSpline(spline.t, np.clip(spline.c, *limits), spline.k), len(reference)


def retime_transfer(commands, hz, limits, arm):
    """Refit the synchronized cycle within the tray cuRobo arm limits."""
    sigma = .06*hz
    pad = round(2*sigma)
    padded = np.pad(commands.astype(float), ((pad, pad), (0, 0)), mode="edge")
    smooth = gaussian_filter1d(padded, sigma, axis=0, mode="nearest")
    smooth[[0, -1]] = commands[[0, -1]]
    spline = make_interp_spline(np.arange(len(smooth))/hz, smooth, bc_type="clamped")
    spline.c[:] = np.clip(spline.c, *limits)
    # Derivative control points bound the speed, acceleration and jerk between samples.
    scale = .94
    for order, bound in enumerate((1.15, 3., 30.), 1):
        peak = np.abs(spline.derivative(order).c[:, arm]).max()
        scale = max(scale, (peak/bound)**(1/order))
    intervals = int(np.ceil((len(smooth)-1)*scale))
    if intervals+1 >= len(commands):
        return None
    spline.t *= intervals/(len(smooth)-1)
    return spline, spline(np.arange(intervals+1)/hz)


def scene(config, *, legacy=False):
    os.environ.update(TRAY_MODE="packing", TRAY_BOX="classic", TRAY_SEED=str(config["seed"]),
                      TRAY_BOX_SHIFT_RIGHT=str(config["box_shift"]), TRAY_LEGACY_LAYOUT="1" if legacy else "0")
    return run_scene_file(ROOT/"scene.py")


def physics_state(model, data):
    initial = np.empty(mj.mj_stateSize(model, STATE))
    mj.mj_getState(model, data, initial, STATE)
    return initial


def actuator_limits(model):
    limits = np.full_like(model.actuator_ctrlrange, [-np.inf, np.inf])
    limited = model.actuator_ctrllimited.astype(bool)
    limits[limited] = model.actuator_ctrlrange[limited]
    return limits.T


def prepare(args):
    with np.load(args.reference) as ref:
        actions, hz, names = ref["action"], float(ref["hz"]), ref["joint_names"].tolist()
        initial = ref["initial_state"] if "initial_state" in ref else None
        body_names = ref["body_names"].tolist() if "body_names" in ref else None
        config = json.loads(str(ref["scene_config"])) if "scene_config" in ref else {
            "seed": args.seed, "box_shift": args.box_shift,
        }
    if config.get("skill", "pack") != "pack":
        raise ValueError("A full packing demonstration is required")
    loaded = scene(config, legacy=initial is None)
    sim = loaded.sim
    try:
        solver = sim.pipeline.solver
        model, data = solver.mj_model, solver.mj_data
        actual = [model.joint(i).name for i in model.actuator_trnid[:, 0]]
        if (actions.ndim != 2 or actions.shape[1] != len(actual) or not np.isfinite(actions).all()
                or names != actual or hz != sim.pipeline.control_hz):
            raise ValueError("Source actions do not match this scene's actuator order and control rate")
        if body_names is not None and body_names != [model.body(i).name for i in range(model.nbody)]:
            raise ValueError("Source initial state belongs to a different scene")
        if initial is None:
            solver.update_data_interval = 0
            solver._update_mjc_data(data, sim.model, sim.state)
            for _ in range(round(.35*hz)):
                sim.step_teleop()
            mj.mj_forward(model, data)
            initial = physics_state(model, data)
        if initial.shape != (mj.mj_stateSize(model, STATE),) or not np.isfinite(initial).all():
            raise ValueError("Source initial state does not match the simulation")
        spline, frames = continuous_path(actions, hz, actuator_limits(model), args.blend, args.pause)
        config.update(hz=hz, frames=frames, reference_frames=len(actions), blend_s=args.blend,
                      pause_s=args.pause, targets=list(loaded.ns["positions"]))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=args.output.parent) as tmp:
            bundle = Path(tmp)/"scenario"
            bundle.mkdir()
            mj.mj_saveModel(model, str(bundle/"scene.mjb"))
            np.savez_compressed(bundle/"motion.npz", knots=spline.t, coefficients=spline.c,
                                degree=spline.k, initial_state=initial, joint_names=names)
            (bundle/"scenario.json").write_text(json.dumps(config, indent=2)+"\n")
            bundle.rename(args.output)
        print(json.dumps(config))
    finally:
        sim.close()


def assess(model, data, targets, monitor):
    from assets import bakery_box
    from packing import MIN_SETTLED_GAP, collision_points, settled_gaps
    from packing_skills import customer_layout

    floor = next(i for i in range(model.ngeom) if model.geom(i).name.startswith("bakery_box_floor_"))
    touching_floor = {model.geom_bodyid[g] for c in data.contact if floor in c.geom and c.dist <= .001
                      for g in c.geom if g != floor}
    center = data.geom_xpos[floor, :2]
    edge = model.geom_size[floor, :2]-bakery_box.BOARD
    hands = {i for i in range(model.nbody) if model.body(i).name.startswith(("deux_left_hand_", "deux_right_hand_"))}
    touching_hand = {b for c in data.contact if c.dist <= 0
                     for a, b in (model.geom_bodyid[c.geom], model.geom_bodyid[c.geom][::-1]) if a in hands}
    packed = []
    centers, half_sizes = {}, {}
    for name in targets:
        body = data.body(name)
        points = collision_points(model, data, body.id)
        lo, hi = points[:, :2].min(axis=0), points[:, :2].max(axis=0)
        centers[name] = (lo+hi)/2
        half_sizes[name] = (hi-lo)/2
        upright = not name.startswith("bread") or body.xmat[8] >= .90
        if (body.id in touching_floor and body.id not in touching_hand and upright
                and np.max(np.abs(points[:, :2]-center)-edge) <= 0
                and np.linalg.norm(data.cvel[body.id, 3:]) <= .010):
            packed.append(name)
    separated = all(gap >= MIN_SETTLED_GAP for _, _, gap in settled_gaps(model, data, packed))
    collisions = monitor.collisions()
    grouped = len(packed) == len(targets) and customer_layout(centers, half_sizes)
    return dict(success=grouped and separated and not collisions, packed=packed,
                grouped=grouped, separated=separated, bag_collisions=collisions)


def random_start(model, initial, targets, rng):
    from layout import scatter

    yaws = {}
    positions = scatter(rng, targets, yaws)
    data = mj.MjData(model)
    mj.mj_setState(model, data, initial, STATE)
    for name, position in positions.items():
        joint = model.body(name).jntadr[0]
        address = model.jnt_qposadr[joint]
        data.qpos[address:address+3] = position
        data.qpos[address+3:address+7] = Rotation.from_euler(
            "z", yaws[name]-90, degrees=True).as_quat(scalar_first=True)
        velocity = model.jnt_dofadr[joint]
        data.qvel[velocity:velocity+6] = 0.
    data.qacc_warmstart[:] = 0.
    mj.mj_step(model, data, nstep=round(.35/model.opt.timestep))
    layout = {name: [*position, yaws[name]] for name, position in positions.items()}
    return physics_state(model, data), layout


def vary_start(model, initial, offsets):
    data = mj.MjData(model)
    mj.mj_setState(model, data, initial, STATE)
    for name, (dx, dy, angle) in offsets.items():
        address = model.jnt_qposadr[model.body(name).jntadr[0]]
        data.qpos[address:address+2] += [dx, dy]
        quat = Rotation.from_quat(data.qpos[address+3:address+7], scalar_first=True)
        data.qpos[address+3:address+7] = (Rotation.from_euler("z", angle, degrees=True)*quat).as_quat(scalar_first=True)
    data.qacc_warmstart[:] = 0
    return physics_state(model, data)


def plan_episode(loaded, model, initial, config, *, trace=None):
    """Generate a new guide in the planning simulation, separate from the open-loop rollout."""
    from deux_robot import HAND_PARTS, SOURCE_HAND_OPEN
    from robosimstudio.solvers.motion.gripper import Gripper

    sim = loaded.sim
    solver = sim.pipeline.solver
    planner_model, data = solver.mj_model, solver.mj_data
    if (model.names != planner_model.names
            or not np.array_equal(model.actuator_trnid, planner_model.actuator_trnid)
            or mj.mj_stateSize(model, STATE) != mj.mj_stateSize(planner_model, STATE)
            or sim.pipeline.control_hz != config["hz"]):
        raise ValueError("Scene rebuilt for planning does not match the saved scenario")
    mj.mj_setState(planner_model, data, initial, STATE)
    mj.mj_forward(planner_model, data)
    solver.update_data_interval = 0
    solver._update_newton_state(sim.model, sim.state, data, sim.state)
    control = sim.pipeline.control.joint_target_q
    values = control.numpy()
    values[:planner_model.nu] = data.ctrl
    control.assign(values)
    # The restored MuJoCo state is already synchronized, including its integration history.
    sim.step_count = 1
    labels = sim.model.joint_label
    starts = sim.model.joint_qd_start.numpy()
    arm = starts[[labels.index(f"deux/arm_r_joint{i}") for i in range(1, 8)]]
    fingers = starts[[labels.index(f"deux/right_hand_{name}") for name in HAND_PARTS]]
    gripper = Gripper(sim.model, fingers, open_q=SOURCE_HAND_OPEN["right"])
    panel = SimpleNamespace(ik=SimpleNamespace(arm_dofs=arm, ee_pose=lambda _: (None, None)),
                            gripper=gripper, aim=lambda *_, **__: None, suspended=False)
    return compile_guide(loaded.ns["packing_guide"], sim, panel, sim.step_teleop, config,
                         preview_state=initial, trace=trace)


def replan_strategy(failure, remaining):
    from packing import GraspLost, GraspUnavailable, TrajectoryUnavailable

    if isinstance(failure, (GraspUnavailable, GraspLost)):
        preferred = "left_strip"
    elif isinstance(failure, TrajectoryUnavailable):
        preferred = "split_rows"
    else:
        preferred = "default"
    return preferred if preferred in remaining else remaining[0]


def compile_guide(guide, sim, panel, step, config, *, preview_state=None, trace=None):
    mode = config.get("mode", "verified")
    if mode not in ("verified", "plan_only"):
        raise ValueError(f"Unknown planning mode: {mode}")
    if mode == "plan_only" and preview_state is None:
        raise ValueError("plan_only requires the initial state")
    bags = sum(n.startswith("bread") for n in config["targets"])
    if preview_state is None or not bags:
        return _compile_layout(guide, sim, panel, step, config, preview_state)

    initial_control = sim.pipeline.control.joint_target_q.numpy().copy()
    initial_step = sim.step_count
    remaining = ["default"]
    if bags > 1:
        remaining.extend(("split_rows", "left_strip"))
    layout = config.get("first_layout", "joint")
    if layout != "joint":
        remaining.remove(layout)
        remaining.append("joint")
    while True:
        events = [] if trace is not None else None
        try:
            result = _compile_layout(partial(guide, layout=layout), sim, panel, step, config, preview_state, events)
            if trace is not None:
                trace.append(dict(layout=layout, accepted=True, frames=len(result[1]), skills=events))
            print(f"[packing] Accepted layout={layout}", flush=True)
            return result
        except RuntimeError as exc:
            if trace is not None:
                trace.append(dict(layout=layout, accepted=False, reason=str(exc), skills=events))
            sim.step_count = initial_step
            _restore(sim, preview_state, initial_control)
            if not remaining:
                raise
            print(f"[packing] Rejected layout={layout}: {exc}", flush=True)
            layout = replan_strategy(exc, remaining)
            remaining.remove(layout)


def _restore(sim, state, values):
    solver = sim.pipeline.solver
    model, data = solver.mj_model, solver.mj_data
    mj.mj_setState(model, data, state, STATE)
    mj.mj_forward(model, data)
    sim.pipeline.control.joint_target_q.assign(values)
    if sim.state is not None:
        solver._update_newton_state(sim.model, sim.state, data, sim.state)


def overlap_hand(actions, fingers, joins):
    """Combine adjacent arm-only and finger-only samples without speeding up either."""
    merged = actions.copy()
    keep = np.ones(len(actions), dtype=bool)
    other = np.ones(actions.shape[1], dtype=bool)
    other[fingers] = False
    for frame, width, retract in joins:
        if width < 1 or frame < width or frame + width > len(actions):
            continue
        left, right = slice(frame-width, frame), slice(frame, frame+width)
        arm, hand = (right, left) if retract else (left, right)
        if (not keep[frame-width:frame+width].all()
                or np.ptp(actions[arm, fingers], axis=0).max() > 1e-6
                or np.ptp(actions[hand, other], axis=0).max() > 1e-6):
            continue
        merged[arm, fingers] = actions[hand, fingers]
        keep[hand] = False
    return merged[keep]


def _compile_layout(guide, sim, panel, step, config, preview_state, events=None):
    from packing import GraspLost

    solver = sim.pipeline.solver
    model, data = solver.mj_model, solver.mj_data
    control = sim.pipeline.control.joint_target_q
    actions, placements, retry_targets = [], {}, set()
    plan_only = config.get("mode") == "plan_only"
    session = SimpleNamespace(arms={"right": panel}, skill_events=None if plan_only else events, plan_only=plan_only)
    joins = []
    hz = config["hz"]

    def overlap(seconds, retract=False):
        joins.append((len(actions), round(seconds*hz), retract))

    if preview_state is not None:
        session.overlap = overlap
    saved = None

    def checkpoint(target, completed):
        nonlocal saved
        placements.update(completed)
        saved = (target, len(actions), len(joins), physics_state(model, data), control.numpy().copy())

    while True:
        routine = guide(sim, session, targets=tuple(config["targets"]), checkpoint=checkpoint,
                        retry_targets=retry_targets)
        try:
            while True:
                next(routine)
                if plan_only:
                    session.advance()
                else:
                    step()
                actions.append(data.ctrl.copy())
        except StopIteration as finished:
            placements.update(finished.value["placement_targets_m"])
            break
        except GraspLost:
            target, frame, join, state, values = saved
            if target in retry_targets:
                raise
            retry_targets.add(target)
            print(f"[packing] Retrying {target} with a different grasp", flush=True)
            # Rewind only the failed pickup in the private guide, including its recorded controls.
            del actions[frame:]
            del joins[join:]
            _restore(sim, state, values)
        finally:
            routine.close()
    actions = np.asarray(actions)
    blend = config.get("blend_s", .08)
    blends = [blend]
    if preview_state is not None:
        blends.extend(width for width in (.06, .04, .02) if width < blend)

    def preview(commands):
        outcome, _ = rollout(model, preview_state, commands, hz, config["targets"])
        if events is not None:
            events.append(dict(skill="preview", **outcome))
        return outcome

    candidates = [(actions, width) for width in blends]
    if joins:
        merged = overlap_hand(actions, panel.gripper.coords, joins)
        if len(merged) < len(actions):
            candidates.insert(0, (merged, blend))

    for source, blend in candidates:
        spline, frames = continuous_path(source, hz, actuator_limits(model), blend, config.get("pause_s", .14))
        commands = spline(np.arange(frames)/hz)
        if preview_state is None:
            return spline, commands, placements
        # Smoothing can displace a package. Compare only the final outcomes of complete previews.
        if sim.state is None:
            commands = commands.astype(control.numpy().dtype)
        if blend == blends[0] and os.getenv("TRAY_PLANNER") == "curobo" and panel is not None:
            faster = retime_transfer(commands, hz, actuator_limits(model), panel.ik.arm_dofs)
            if faster is not None:
                fast_spline, fast_commands = faster
                fast_commands = fast_commands.astype(commands.dtype)
                if plan_only:
                    return fast_spline, fast_commands, placements
                outcome = preview(fast_commands)
                if outcome["success"]:
                    print(f"[packing] Retimed {len(commands)} to {len(fast_commands)} frames", flush=True)
                    return fast_spline, fast_commands, placements
        if plan_only:
            return spline, commands, placements
        outcome = preview(commands)
        print(f"[packing] Preview blend={blend}: {outcome}", flush=True)
        if outcome["success"]:
            return spline, commands, placements
    raise RuntimeError(f"No continuous trajectory passed the final packing check: {outcome}")


def continuous_pack(sim, session, guide, targets):
    status = session.host_widgets["packing_status"]
    try:
        status.content = "**전체 궤적 계획 중** · 계산 후 자동으로 출발합니다."
        result = yield from run_continuous(sim, session, guide, targets, status)
    except GeneratorExit:
        status.content = "포장 중단"
        raise
    except Exception:
        status.content = "포장 실패 · Reset 후 다시 실행하세요."
        raise
    status.content = f"**포장 성공** · {len(result['packed'])}개 적재 완료"
    return result


def run_continuous(sim, session, guide, targets, status):
    from motion_primitives import Motion

    with Motion(sim, session, "right") as live:
        if sim.step_count == 0:
            for _ in range(round(.35*live.hz)):
                yield
        model = live.model
        data = mj.MjData(model)
        initial = physics_state(model, live.data)
        mj.mj_setState(model, data, initial, STATE)
        mj.mj_forward(model, data)
        substeps = round(1/(live.hz*model.opt.timestep))
        if not np.isclose(substeps*model.opt.timestep*live.hz, 1):
            raise ValueError("Simulation step does not divide the control period")
        # Run the guide on private physics and controls without advancing the GUI.
        values = live.ctrl.numpy().copy()
        control = SimpleNamespace(numpy=lambda: values, assign=lambda q: np.copyto(values, q))
        solver = SimpleNamespace(mj_model=model, mj_data=data, update_data_interval=0)
        pipeline = SimpleNamespace(solver=solver, control_hz=live.hz,
                                   control=SimpleNamespace(joint_target_q=control))
        shadow = SimpleNamespace(model=sim.model, pipeline=pipeline, step_count=1, state=None)
        panel = SimpleNamespace(ik=SimpleNamespace(arm_dofs=live.arm, ee_pose=lambda _: (None, None)),
                                gripper=live.panel.gripper, aim=lambda *_, **__: None, suspended=False)

        def step():
            data.ctrl[:] = values[:model.nu]
            mj.mj_step(model, data, nstep=substeps)

        mode = os.getenv("TRAY_PLAN_MODE", "verified")
        print(f"[packing] Planning full trajectory ({mode})", flush=True)
        if mode == "plan_only":
            status.content = "**전체 궤적 계획 중** · 사전 물리 검증 없이 실행합니다."
        config = dict(hz=live.hz, targets=targets, mode=mode)
        _, commands, placements = compile_guide(guide, shadow, panel, step, config, preview_state=initial)
        print(f"[packing] Playing {len(commands)} continuous commands", flush=True)
        status.content = f"**연속 실행 중** · 궤적 길이 {len(commands)/live.hz:.1f}초"
        monitor = BagContacts(model, live.data, targets)
        for frame, command in enumerate(commands):
            live.values[:model.nu] = command
            live.ctrl.assign(live.values)
            yield
            monitor.observe(live.data, (frame+1)*substeps-1)
        live.panel.grip_request = 0.
        for frame in range(round(.4*live.hz)):
            yield
            monitor.observe(live.data, (len(commands)+frame+1)*substeps-1)
        mj.mj_forward(model, live.data)
        result = assess(model, live.data, targets, monitor)
        print(f"[packing] {result}", flush=True)
        if not result["success"]:
            raise RuntimeError(f"Final packing check failed: {result}")
        return dict(result, placement_targets_m=placements, frames=len(commands))


class BagContacts:
    """Track contacts through the whole take without interrupting the controller."""

    def __init__(self, model, data, targets):
        self.dt = model.opt.timestep
        self.bags = {model.body(n).id: n for n in targets if n.startswith("bread_")}
        self.height = {b: data.xpos[b, 2] for b in self.bags}
        self.touches = {b: [] for b in self.bags}
        self.hits = {}
        ids = model.geom_bodyid
        labels = [model.body(b).name if b else model.geom(i).name for i, b in enumerate(ids)]
        self.pairs = {}
        for i in np.flatnonzero(np.isin(ids, list(self.bags))):
            for j, label in enumerate(labels):
                if ids[i] == ids[j] or label.startswith(("tray_floor_", "bakery_box_floor_")):
                    continue
                self.pairs[i, j] = self.pairs[j, i] = (int(ids[i]), label)

    def observe(self, data, step):
        contacts = data.contact
        for i, j in contacts.geom[contacts.dist <= 0]:
            pair = self.pairs.get((i, j))
            if pair is None:
                continue
            bag, other = pair
            if other.startswith("deux_right_hand_"):
                touches = self.touches[bag]
                if not touches or (step-touches[-1][1])*self.dt > .10:
                    touches.append([step, step, False])
                touches[-1][1] = step
                if data.xpos[bag, 2] > self.height[bag]+.025:
                    touches[-1][2] = True
            else:
                self.hits.setdefault((self.bags[bag], other), step)

    def collisions(self):
        hits = self.hits.copy()
        for bag, touches in self.touches.items():
            # Only the sustained hand contact that lifted the bag is intentional.
            for index, (start, _, lifted) in enumerate(touches):
                if index or not lifted:
                    hits.setdefault((self.bags[bag], "right_hand"), start)
        return [dict(bag=bag, other=other, time_s=round(step*self.dt, 5))
                for (bag, other), step in sorted(hits.items(), key=lambda item: item[1])]


def rollout(model, initial, actions, hz, targets):
    data = mj.MjData(model)
    mj.mj_setState(model, data, initial, STATE)
    mj.mj_forward(model, data)
    substeps = round(1/(hz*model.opt.timestep))
    if not np.isclose(substeps*model.opt.timestep*hz, 1):
        raise ValueError("Simulation step does not divide the saved control period")
    monitor = BagContacts(model, data, targets)
    qpos, qvel = [], []
    for frame, action in enumerate(actions):
        qpos.append(data.qpos.copy())
        qvel.append(data.qvel.copy())
        data.ctrl[:] = action
        for tick in range(substeps):
            mj.mj_step(model, data)
            monitor.observe(data, frame*substeps+tick)
    for tick in range(round(.4*hz)*substeps):
        mj.mj_step(model, data)
        monitor.observe(data, len(actions)*substeps+tick)
    mj.mj_forward(model, data)
    outcome = assess(model, data, targets, monitor)
    return outcome, dict(qpos=qpos, qvel=qvel, action=actions, hz=hz, initial_state=initial,
                         final_qpos=data.qpos.copy())


def render_preview(directory, config, replay, loaded=None):
    from record_packing import render_take

    own_scene = loaded is None
    if own_scene:
        loaded = scene(config)
    sim = loaded.sim
    try:
        solver = sim.pipeline.solver
        model = solver.mj_model
        data = mj.MjData(model)
        sample = sim.model.state()
        stride = max(1, round(config["hz"]/25))
        poses = []
        for q in [*replay["qpos"][::stride], replay["final_qpos"]]:
            data.qpos[:] = q
            mj.mj_forward(model, data)
            solver._update_newton_state(sim.model, sample, data, sample)
            poses.append(sample.body_q.numpy())
        np.savez_compressed(directory/"poses.npz", body_q=poses, labels=sim.model.body_label,
                            fps=round(config["hz"]/stride), seed=config["seed"], mode="packing")
        render_take(directory, ["packing"], sim=sim)
    finally:
        if own_scene:
            sim.close()


def collect(args):
    config = json.loads((args.scenario/"scenario.json").read_text())
    model = mj.MjModel.from_binary_path(str(args.scenario/"scene.mjb"))
    with np.load(args.scenario/"motion.npz") as saved:
        spline = BSpline(saved["knots"], saved["coefficients"], int(saved["degree"]), extrapolate=False)
        initial, names = saved["initial_state"], saved["joint_names"]
    if names.tolist() != [model.joint(i).name for i in model.actuator_trnid[:, 0]]:
        raise ValueError("Saved spline and scene have different actuator orders")
    if initial.shape != (mj.mj_stateSize(model, STATE),) or not np.isfinite(initial).all():
        raise ValueError("Saved initial state does not match the scene")
    hz = config["hz"]
    actions = spline(np.arange(config["frames"])/hz)
    if actions.shape != (config["frames"], model.nu) or not np.isfinite(actions).all():
        raise ValueError("Saved spline does not cover the scenario's actuator commands")
    args.output.mkdir(parents=True)
    accepted = args.output/"accepted"
    accepted.mkdir()
    rng = np.random.default_rng(args.seed)
    preview = None
    with ExitStack() as stack:
        config["mode"] = args.mode
        changed = bool(args.random_layout or args.jitter or args.yaw or args.mode == "plan_only")
        loaded = None
        if changed:
            os.environ.setdefault("TRAY_PLANNER", "curobo")
            loaded = scene(config)
            stack.callback(loaded.sim.close)
            (args.output/"plans").mkdir()
        manifest = dict(config, scenario=str(args.scenario.resolve()), trials=args.trials, sampling_seed=args.seed,
                        random_layout=args.random_layout, jitter_m=args.jitter, yaw_deg=args.yaw, replanned=changed,
                        planner=os.environ["TRAY_PLANNER"] if changed else None)
        (args.output/"collection.json").write_text(json.dumps(manifest, indent=2)+"\n")
        log = stack.enter_context((args.output/"attempts.jsonl").open("w"))
        for index in range(args.trials):
            start, commands = initial, actions
            plan = dict(trial=index, replanned=changed, mode=args.mode)
            if args.random_layout:
                start, plan["layout_xyz_yaw_deg"] = random_start(model, initial, config["targets"], rng)
            else:
                offsets = {name: [*rng.uniform(-args.jitter, args.jitter, 2), rng.uniform(-args.yaw, args.yaw)]
                           for name in config["targets"]}
                plan["offsets"] = offsets
                if args.jitter or args.yaw:
                    start = vary_start(model, initial, offsets)
            if changed:
                plan["planning_attempts"] = []
                started = perf_counter()
                try:
                    fitted, commands, placements = plan_episode(loaded, model, start, config,
                                                                trace=plan["planning_attempts"])
                except RuntimeError as exc:
                    plan["planning_s"] = perf_counter() - started
                    print(json.dumps(dict(plan, success=False, planning_error=str(exc))), file=log, flush=True)
                    continue
                plan["planning_s"] = perf_counter() - started
                path = args.output/"plans"/f"plan_{index:06d}.npz"
                np.savez_compressed(path, initial_state=start, knots=fitted.t, coefficients=fitted.c,
                                    degree=fitted.k, frames=len(commands), hz=hz, joint_names=names,
                                    target_names=list(placements), placement_targets_m=list(placements.values()))
                plan.update(plan_file=str(path.relative_to(args.output)), placement_targets_m=placements)
            outcome, replay = rollout(model, start, commands, hz, config["targets"])
            if outcome["success"]:
                path = accepted/f"episode_{index:06d}.npz"
                with TemporaryDirectory(dir=accepted) as tmp:
                    pending = Path(tmp)/path.name
                    np.savez_compressed(pending, **replay, joint_names=names)
                    pending.replace(path)
                outcome["episode"] = str(path.relative_to(args.output))
                if preview is None and args.video:
                    preview = replay
            print(json.dumps(dict(plan, **outcome)), file=log, flush=True)
        print(f"{len(list(accepted.glob('*.npz')))}/{args.trials} successful rollouts")
        if preview is not None:
            render_preview(args.output, config, preview, loaded)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True)
    save = commands.add_parser("prepare", help="Compile one saved demonstration into a scenario")
    save.add_argument("reference", type=Path)
    save.add_argument("output", type=Path)
    save.add_argument("--seed", default="2", help="Tray layout for older references")
    save.add_argument("--box-shift", type=float, default=0., help="Box offset for older references in meters")
    save.add_argument("--blend", type=float, default=.08, help="Spline blending scale in seconds")
    save.add_argument("--pause", type=float, default=.14, help="Retained duration of near-stationary blocks")
    save.set_defaults(run=prepare)
    run = commands.add_parser("collect", help="Run the complete scenario and save successful trials")
    run.add_argument("scenario", type=Path)
    run.add_argument("output", type=Path)
    run.add_argument("--mode", choices=("verified", "plan_only"), default=os.getenv("TRAY_PLAN_MODE", "verified"))
    run.add_argument("--trials", type=int, default=1)
    run.add_argument("--seed", type=int, default=0, help="Perturbation RNG seed")
    run.add_argument("--random-layout", action="store_true", help="Resample the entire tray before each plan")
    run.add_argument("--jitter", type=float, default=0., help="Initial per-object XY jitter in meters")
    run.add_argument("--yaw", type=float, default=0., help="Initial per-object yaw jitter in degrees")
    run.add_argument("--video", action="store_true", help="Render the first successful rollout")
    run.set_defaults(run=collect)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output directory")
    if args.run is prepare and (not 0 < args.blend or not 0 <= args.pause
                                or not np.isfinite([args.blend, args.pause, args.box_shift]).all()):
        parser.error("Blend must be positive and pause nonnegative")
    if args.run is collect and (args.trials < 1 or min(args.jitter, args.yaw) < 0
                                or not np.isfinite([args.jitter, args.yaw]).all()):
        parser.error("Trials must be positive and jitter and yaw nonnegative")
    if args.run is collect and args.random_layout and (args.jitter or args.yaw):
        parser.error("Choose full tray resampling or relative offsets")
    args.run(args)


if __name__ == "__main__":
    main()
