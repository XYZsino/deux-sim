"""Run the DEUX cola GR00T policy in a live or headless simulation."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from time import perf_counter
import json

import msgpack
import mujoco
from camera_models import sensor_rgb
import numpy as np
from scipy.spatial.transform import Rotation
import zmq

from collect_episode import CAMERAS, ROOT, bbox_image, ee, live_policy_cameras, open_layout
from motion_primitives import solve_wrist_ik


def encode_array(array):
    # Numeric subset of the upstream msgpack_numpy wire format.
    return {b"nd": True, b"type": array.dtype.str, b"kind": b"", b"shape": array.shape,
            b"data": array.tobytes()}


def decode_array(obj):
    if b"nd" not in obj:
        return obj
    if obj[b"nd"] is not True or obj[b"type"] != "<f4" or obj[b"kind"] != b"":
        raise ValueError("Expected a float32 action array")
    return np.frombuffer(obj[b"data"], dtype="<f4").reshape(obj[b"shape"])


def request(socket, endpoint, **data):
    socket.send(msgpack.packb(dict(endpoint=endpoint, data=data), default=encode_array))
    return receive(socket)


def receive(socket):
    result = msgpack.unpackb(socket.recv(), raw=False, object_hook=decode_array)
    if isinstance(result, dict) and "error" in result:
        raise RuntimeError(result["error"])
    return result


def rotation_matrix(values):
    x, y = values.reshape(2, 3).astype(float)
    if np.linalg.norm(x) < 1e-6:
        raise ValueError("Degenerate first rotation axis")
    x /= np.linalg.norm(x)
    y -= (x @ y) * x
    if np.linalg.norm(y) < 1e-6:
        raise ValueError("Collinear rotation axes")
    y /= np.linalg.norm(y)
    return np.stack([x, y, np.cross(x, y)])


SIDES = ("left", "right")
OFFSET = {"left": 4, "right": 18}  # first arm joint in the 40-joint DEUX order; the 7 fingers follow


def wrist_pose(data, side="right"):
    pose = ee(data, side)
    return np.r_[pose[:3], Rotation.from_quat(pose[3:]).as_matrix()[:2].ravel()]


def model_sides(config):
    """Arms the served checkpoint observes and drives, read from its modality config."""
    keys = config["state"]["as_json"]["modality_keys"]
    return SIDES if "left_eef" in keys else ("right",)


def nearest_side(data, target):
    return min(SIDES, key=lambda s: np.linalg.norm(data.body(f"deux_{s}_arm_hand").xpos - data.body(target).xpos))


def predict(socket, obs, sides=("right",)):
    return action_chunk(request(socket, "get_action", observation=obs), sides)


def action_chunk(reply, sides=("right",)):
    """Per step, the sides' poses and fingers side by side: (T, 9 * len(sides)) and (T, 7 * len(sides))."""
    action, _ = reply
    poses = np.concatenate([action[s + "_eef"] for s in sides], axis=-1)
    fingers = np.concatenate([action[s + "_hand"] for s in sides], axis=-1)
    if (poses.ndim != 3 or poses.shape[0] != 1 or poses.shape[1] < 1
            or poses.shape[2] != 9 * len(sides) or fingers.shape != (1, poses.shape[1], 7 * len(sides))
            or not np.isfinite(poses).all() or not np.isfinite(fingers).all()):
        raise ValueError("Invalid DEUX action chunk")
    return poses[0], fingers[0]


def play_chunks(steps, horizon, prefetch, submit, measure, execute):
    """Advance frame only after a control step. Only this loop replaces the active chunk."""
    if steps < 1:
        raise ValueError("Expected positive steps")
    frame = queries = 0
    active = pending = last_goal = None
    events = []
    while frame < steps:
        if pending is None and (active is None or (
                next_switch - frame <= prefetch and next_switch < steps)):
            observed = frame
            started = perf_counter()
            pending = submit()
            queries += 1
        if pending is not None and (active is None or (
                frame >= next_switch and (not prefetch or pending.done() or frame - origin >= len(active[0])))):
            fresh = pending.result()
            if queries == 1:
                horizon, prefetch = chunk_settings(len(fresh[0]), horizon, prefetch)
            pending = None
            offset = frame - observed
            event = dict(frame=frame, observation_frame=observed, skipped_steps=offset,
                         observation_to_switch_ms=round(1000 * (perf_counter()-started), 2))
            if offset >= len(fresh[0]):
                events.append(dict(event, expired=True))
                active = None
                continue
            old_index = frame - origin if active is not None else 0
            old_next = (active[0][old_index].tolist() if active is not None
                        and old_index < len(active[0]) else None)
            events.append(dict(event, expired=False, measured=measure().tolist(),
                               last_sent=last_goal, old_next=old_next,
                               new_first=fresh[0][offset].tolist()))
            active, origin = fresh, observed
            next_switch = min(frame + horizon, origin + len(active[0]))
        index = frame - origin
        goal = active[0][index]
        execute(goal, active[1][index])
        last_goal = goal.tolist()
        frame += 1
    return queries, events


def selected_target(session):
    """(body, prompt image) that select_object left for this pickup. One use: the image shows the pickup's
    first moment, so a retry must select again."""
    selected = getattr(session, "selected_object", None) or {}
    prompt = selected.pop("prompt", None)
    if prompt is None:
        raise ValueError("No target image: run select_object right before pick_vla, or name a target")
    if not selected["body"].startswith("cola"):
        raise ValueError(f"This checkpoint picks only cola cans, but {selected['body']} is selected")
    return selected["body"], prompt


def policy_io(sim, coords, dofs, cameras, rigs, ids, side="right", sides=("right",), prompt=None):
    """`sides` are the arms the checkpoint observes and drives; `side` is the hand named in the prompt.

    A right-only checkpoint gets the original prompt. A two-arm checkpoint gets the hand-specific prompt
    of its evaluation runs (run/cola_bimanual1200/eval). `prompt` is the head image with the target boxed;
    without it the first observation draws one from `ids`."""
    solver = sim.pipeline.solver
    model, data = solver.mj_model, solver.mj_data
    joints = model.actuator_trnid[:, 0]
    ctrl = sim.pipeline.control.joint_target_q
    values = ctrl.numpy().copy()
    values[dofs] = data.qpos[coords]
    text = "Pick up the coke can." if sides == ("right",) else f"Pick up the coke can with {side} hand."

    def measure():
        mujoco.mj_kinematics(model, data)
        return np.concatenate([wrist_pose(data, s) for s in sides])

    def observe():
        nonlocal prompt
        pose = measure()
        views = {cam.name: rig.render(sim.state)[cam.name] for cam, rig in zip(cameras, rigs)}
        rgb = {cam.name: sensor_rgb(cam, views[cam.name]["rgb"][..., :3]) for cam in cameras}
        if prompt is None:
            prompt, box = bbox_image(rgb[CAMERAS[0]], views[CAMERAS[0]]["seg"], ids, outline="lime")
            if box is None:
                raise ValueError("Target invisible at episode start")
        rgb["zed2i_left_bbox_prompt"] = prompt
        q = data.qpos[coords]
        state = {}
        for s, pose_s in zip(sides, pose.reshape(len(sides), 9)):
            o = OFFSET[s]
            state.update({s + "_arm": q[o:o + 7], s + "_hand": q[o + 7:o + 14], s + "_eef": pose_s})
        obs = dict(video={k: v[None, None].copy() for k, v in rgb.items()},
                   state={k: v.astype("float32")[None, None] for k, v in state.items()},
                   language={"annotation.human.task_description": [[text]]})
        return obs

    def execute(goal, fingers):
        base = data.body("deux_base_link")
        basis = base.xmat.reshape(3, 3)
        for s, goal_s, fingers_s in zip(sides, goal.reshape(-1, 9), fingers.reshape(-1, 7)):
            o = OFFSET[s]
            arm = solve_wrist_ik(model, data, joints[o:o + 7], model.body(f"deux_{s}_arm_hand").id,
                                 base.xpos + basis @ goal_s[:3], basis @ rotation_matrix(goal_s[3:]), closest=True)
            values[dofs[o:o + 7]] = arm
            values[dofs[o + 7:o + 14]] = np.clip(fingers_s, *model.jnt_range[joints[o + 7:o + 14]].T)
        ctrl.assign(values)

    return measure, observe, execute


def live_request(live, socket, stopping, endpoint, **data):
    from skill_runtime import async_request

    # Each execution owns its REQ socket. Closing it discards any late reply.
    with async_request(live, "groot_" + endpoint, 120, stopping) as (_, _, check):
        socket.send(msgpack.packb(dict(endpoint=endpoint, data=data), default=encode_array),
                    flags=zmq.DONTWAIT)
        while not socket.poll(0, zmq.POLLIN):
            check()
            yield
        reply = receive(socket)
        check()
        return reply


def completed_reply(reply):
    yield from ()
    return reply


def chunk_settings(model_steps, horizon, refill_steps):
    if horizon is None:
        horizon = model_steps
    if not 1 <= horizon <= model_steps:
        raise ValueError(f"Expected horizon between 1 and model chunk length {model_steps}")
    return horizon, refill_threshold(horizon, refill_steps)


def refill_threshold(horizon, steps):
    if steps is None:
        return min(horizon - 1, max(1, int(0.4 * horizon)))
    if not 0 <= steps < horizon:
        raise ValueError("Expected 0 <= refill steps < horizon")
    return steps


def live_pick(live, target, steps, horizon, port, stopping, refill_steps=None, side=None):
    """Execute the cola policy on the existing physics thread.

    The served checkpoint decides the observation: right-arm only, or both arms with a hand-specific
    prompt. `side` is the hand that must lift the can; by default the hand nearer to it.
    Without `target` the policy gets the item and the boxed image that select_object left on the session."""
    from handoff import ToolStopped
    from motion_primitives import Motion

    sim = live.sim
    contacts = live.ns["hand_contacts"]
    target, prompt = (target, None) if target else selected_target(live.session)
    with ExitStack() as stack:
        socket = zmq.Context.instance().socket(zmq.REQ)
        stack.callback(socket.close, linger=0)
        socket.connect(f"tcp://127.0.0.1:{port}")
        sides = model_sides((yield from live_request(live, socket, stopping, "get_modality_config")))
        side = side or (nearest_side(sim.pipeline.solver.mj_data, target) if len(sides) == 2 else "right")
        if side not in sides:
            raise ValueError(f"The served GR00T checkpoint drives only the {' and '.join(sides)} arm")
        motion = stack.enter_context(Motion(sim, live.session, side))
        if any(contacts(sim).values()):
            raise ValueError("Release held objects before GR00T pickup")
        model = motion.model
        start_z = float(motion.data.body(target).xpos[2])
        names = [model.joint(i).name.removeprefix("deux_") for i in motion.joint_ids]
        slots = [sim.model.joint_label.index("deux/" + name) for name in names]
        dofs = sim.model.joint_qd_start.numpy()[slots]
        coords = model.jnt_qposadr[motion.joint_ids]
        o = OFFSET[side]
        if (len(names) != 40 or not np.array_equal(dofs[o:o + 7], motion.arm)
                or not np.array_equal(dofs[o + 7:o + 14], motion.fingers)):
            raise ValueError(f"Unexpected DEUX {side}-arm or finger joint order")
        yield from live_request(live, socket, stopping, "reset")
        cameras, rigs, ids = live_policy_cameras(sim, target)
        _, observe, apply = policy_io(sim, coords, dofs, cameras, rigs, ids, side, sides, prompt)
        frame = 0
        pending = None

        def start_request():
            return live_request(live, socket, stopping, "get_action", observation=observe())

        try:
            while frame < steps:
                if pending is None:
                    observed = frame
                    pending = start_request()
                reply = yield from pending
                pending = None
                poses, fingers = action_chunk(reply, sides)
                if frame == 0:
                    horizon, threshold = chunk_settings(len(poses), horizon, refill_steps)
                offset = frame - observed
                count = min(horizon, len(poses) - offset, steps - frame)
                chunk_start = sim.time
                for index in range(count):
                    if stopping():
                        raise ToolStopped()
                    remaining = count - index
                    if pending is None and remaining <= threshold and frame + remaining < steps:
                        observed = frame
                        pending = start_request()
                        # Send now, then consume buffered actions while the server predicts.
                        try:
                            next(pending)
                        except StopIteration as ready:
                            pending = completed_reply(ready.value)
                    apply(poses[offset + index], fingers[offset + index])
                    frame += 1
                    until = chunk_start + (index + 1) / 30
                    yield
                    while sim.time < until - 1e-8:
                        yield
        finally:
            if pending is not None:
                pending.close()
        lift = float(motion.data.body(target).xpos[2] - start_z)
        if lift <= .045 or target not in contacts(sim)[side]:
            raise RuntimeError(f"GR00T {side}-hand pickup failed for {target}: lift={lift:.3f} m")
        motion.panel.grip_request = 1.
        return dict(target=target, side=side, lift_m=lift, target_contact=True)


def rollout(layout, port, steps, horizon, stack, prefetch=None):
    from scene import hand_contacts

    context = stack.enter_context(zmq.Context())
    worker = stack.enter_context(ThreadPoolExecutor(max_workers=1))

    def connect():
        socket = context.socket(zmq.REQ)
        socket.setsockopt(zmq.RCVTIMEO, 120000)
        socket.setsockopt(zmq.SNDTIMEO, 10000)
        socket.connect(f"tcp://127.0.0.1:{port}")
        return socket

    socket = worker.submit(connect).result()
    stack.callback(lambda: worker.submit(socket.close, linger=0).result())
    sides = model_sides(worker.submit(request, socket, "get_modality_config").result())
    worker.submit(request, socket, "reset").result()
    sim, meta, _, coords, dofs, cameras, rigs, ids = open_layout(ROOT / "layouts" / layout, stack)
    side = meta["side"]
    if side not in sides or not meta["target"].startswith("cola"):
        raise ValueError(f"This checkpoint requires a {' or '.join(sides)}-hand cola layout")
    solver = sim.pipeline.solver
    model, data = solver.mj_model, solver.mj_data
    target = meta["target"]
    start_z = data.body(target).xpos[2]
    measure, observe, apply = policy_io(sim, coords, dofs, cameras, rigs, ids, side, sides)

    def submit():
        return worker.submit(predict, socket, observe(), sides)

    def execute(goal, fingers):
        apply(goal, fingers)
        sim.step_teleop()

    queries, boundaries = play_chunks(steps, horizon, prefetch, submit, measure, execute)
    lift = float(data.body(target).xpos[2] - start_z)
    contact = target in hand_contacts(sim)[side]
    return dict(layout=layout, side=side, steps=steps, queries=queries, chunk_boundaries=boundaries, lift_m=lift,
                target_contact=contact, success=bool(lift > .045 and contact))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", default="layout_1/right_cola")
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--steps", type=int, default=150)
    parser.add_argument("--horizon", type=int, help="Default: action chunk length returned by the model")
    parser.add_argument("--refill-steps", "--prefetch-steps", dest="prefetch_steps", type=int,
                        help="Request the next chunk this many control steps before handoff")
    args = parser.parse_args()
    if args.prefetch_steps is not None and (args.prefetch_steps < 0 or (args.horizon is not None and args.prefetch_steps >= args.horizon)):
        parser.error("Expected 0 <= prefetch-steps < horizon")
    if args.steps < 1 or (args.horizon is not None and args.horizon < 1):
        parser.error("Expected positive steps and horizon")
    with ExitStack() as stack:
        print(json.dumps(rollout(args.layout, args.port, args.steps, args.horizon, stack, args.prefetch_steps)))
