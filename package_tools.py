"""Bread bag and wrapped mochi pickup and placement with the DEUX hands."""
from functools import partial

import numpy as np

from ros2.composites import mochi_steps

from cafe_navigation import drive_to
from delivery import tray_items
from handoff import settle
from motion_primitives import Motion
from pick_tools import HeldGripper, yaw
from primitive_place import release, transport


# Right-hand joint targets for the v6 fold at a 620 mm dock distance. Mirror for left.
ARM = np.array([.322082, .521964, -.370454, -1.955878, -.954742, -.211879, -.500740])
PINCH = np.array([0., -1.327, .315, .819, 1.543, -1.530, -.122])


# Mirrored right-arm IK waypoints for the 617 mm dock. Only Align Pick sets the lift.
MOCHI_LIFT = -.10
MOCHI_TRAVEL = np.array([-.82, .5, 0., -2.08, 0., .45, 0.])
MOCHI_REACH_CONTROL = np.array([.1, .48, -.35, -2.08, -.5, -.1, -.3])
MOCHI_HIGH = np.array([.616181, .481193, -.427250, -1.824840, -.586557, -.656668, -.697425])
MOCHI_HOVER = np.array([.406587, .462275, -.556619, -1.523614, -.815604, -.197476, -.468573])
MOCHI_GRASP = np.array([0.3851018, 0.44178772, -0.57750668, -1.43127736, -0.84862776, -0.10382024, -0.42574428])
MOCHI_OPEN = np.array([0., -.46, .18, .6, .7, -.6, -.7])
MOCHI_PINCH = np.array([0., -1.06, .29, .99, 1.19, -.99, -1.19])
MOCHI_HOLD = np.array([-.12, -1.02, .36, .76, 1.12, -.76, -1.12])


def shelf_items(data, context):
    origin = context["origin"]
    for name in context["kinds"]:
        x, y, z = data.body(name).xpos
        if (.44 < x - origin[0] < .81 and abs(y - context["shelf_center_y"]) < 1.3
                and abs(z - origin[2] - context["height"]) < .01):
            yield name


def install(context, pair=()):
    kinds, contacts = context["kinds"], context["hand_contacts"]
    origin, tray = context["origin"], context["tray"]
    ready = {}

    def check_upright(body):
        if body.xmat[8] < .995 or abs(np.cos(yaw(body))) > .05:
            raise RuntimeError("Package must be upright in its shelf orientation")

    def execute(side, kind, action, sim, session, stopping=None):
        mochi = kind in context["mochi_flavors"]
        sign = 1 if side == "right" else -1
        with Motion(sim, session, side) as motion:
            data, axes = motion.data, motion.axes
            panel = motion.panel
            joints = np.r_[axes, motion.arm, motion.fingers]
            if sim.step_count == 0 or action.startswith("align_"):
                ready.clear()

            def clear():
                touching = contacts(sim)
                if any(touching.values()):
                    raise RuntimeError(f"Unexpected hand contact during {action}/{side}/{kind}: {touching}")

            def held():
                touching = contacts(sim)
                if touching[side] != [target] or sum(map(len, touching.values())) != 1:
                    raise RuntimeError(f"Expected only {target} in {side} hand, got {touching}")

            if action == "align_pick":
                clear()
                candidates = [n for n in shelf_items(data, context) if kinds[n] == kind]
                if not candidates:
                    raise RuntimeError(f"No {kind} on pickup shelf")
                target = min(candidates, key=lambda n: data.body(n).xpos[0])
                body = data.body(target)
                check_upright(body)
                pos = body.xpos.copy()
                distance = .617 if mochi else .62
                dock = np.r_[pos[:2] + [-distance, sign * .18], 0.]
                if mochi:
                    yield from motion.move(axes[3:4], [MOCHI_LIFT], 2.5, check=clear)
                    for _ in range(round(3 * motion.hz)):
                        yield
                        clear()
                        if abs(motion.measured(axes[3:4])[0] - MOCHI_LIFT) < .008 and abs(data.qvel[axes[3]]) < .005:
                            break
                    else:
                        raise RuntimeError("Lift did not settle before mochi pickup")
                else:
                    yield from motion.move(axes[3:4], [0.], 1.5, check=clear)
                folded = -MOCHI_TRAVEL if mochi else np.array([.55, -.5, 0., 1.94, 0., 0., 0.])
                arms = [session.arms[s].ik.arm_dofs for s in ("left", "right")]
                group = np.r_[*arms, motion.fingers]
                bend = None
                if mochi:
                    # Lead with the elbows while both shoulders draw the hands clear of the shelf.
                    bend = motion.values[group].copy()
                    bend[[3, 10]] = [folded[3], -folded[3]]
                yield from motion.move(group, np.r_[folded, -folded, panel.gripper.open_q], 2., check=clear, bend=bend)
                yield from drive_to(motion, origin, context["costmap"], dock, check=clear)
                if mochi:
                    # Arc directly into hover without stopping at the carry pose.
                    yield from motion.move(np.r_[motion.arm, motion.fingers],
                                           sign * np.r_[MOCHI_HOVER, MOCHI_OPEN], 2., check=clear,
                                           bend=sign * np.r_[MOCHI_REACH_CONTROL, MOCHI_OPEN])
                else:
                    yield from motion.move(motion.arm, sign * ARM, 1.6, check=clear)
                    yield from motion.move(axes[3:4], [-.15], 1.8, check=clear)
                for _ in range(round(.5 * motion.hz)):
                    yield
                    clear()
                if np.linalg.norm(body.xpos - pos) > .004:
                    raise RuntimeError("Package moved during alignment")
            elif action == "align_place":
                items = contacts(sim)[side]
                if len(items) != 1 or kinds.get(items[0]) != kind or not isinstance(panel.gripper, HeldGripper):
                    raise RuntimeError(f"No confirmed {kind} grasp in {side} hand")
                target = items[0]
                held()
                prior = tray_items(sim, kinds, tray, contacts)
                expected = set(pair[:pair.index(target)]) if pair else set()
                if prior != expected:
                    raise RuntimeError(f"Expected {sorted(expected)} on tray, got {sorted(prior)}")
                counts = {"mochi": 2} if pair else {kind: 1}
                yield from transport(motion, side, target, dict(context, counts=counts), prior)
                held()
            else:
                if ready.get("command") != (side, kind, action):
                    raise RuntimeError(f"Run align_{action}/{side}/{kind} first")
                plan = ready.copy()
                ready.clear()
                target = plan["target"]
                body = data.body(target)
                if (np.max(abs(motion.measured(joints) - plan["q"])) > .035
                        or np.linalg.norm(body.xpos - plan["pos"]) > (.004 if action == "pick" else .025)):
                    raise RuntimeError("Package or robot moved. Align again")
                if action == "place":
                    held()
                    yield from release(motion, side, target, context, plan["prior"],
                                       release_q=sign * MOCHI_OPEN if mochi else None)
                    return
                clear()
                check_upright(body)
                start = body.xpos[2]
                if mochi:
                    # Start closing just before the wrist finishes descending.
                    windows = np.repeat([[0., .50], [.64, 1.]], 7, axis=1)
                    yield from motion.move(np.r_[motion.arm, motion.fingers],
                                           sign * np.r_[MOCHI_GRASP, MOCHI_PINCH], 1.22, windows=windows)
                else:
                    yield from motion.move(motion.fingers, sign * PINCH, .65)
                held()
                if mochi:
                    yield from motion.move(np.r_[motion.arm, motion.fingers],
                                           sign * np.r_[MOCHI_HIGH, MOCHI_HOLD], 1.7, check=held)
                else:
                    yield from motion.move(axes[3:4], [-.015], 1.6, check=held)
                for _ in range(round((.6 if mochi else 1.5) * motion.hz)):
                    yield
                    held()
                if body.xpos[2] - start < .08:
                    raise RuntimeError("Package lift below 80 mm")
                panel.gripper = HeldGripper(panel, motion.values)
                panel.grip_request = 1.
                return
            if stopping and stopping():
                if action == "align_place":
                    yield from settle(sim, contacts, side, target)
                yield from settle(sim, contacts)
            ready.update(prior=prior if action == "align_place" else set(),
                         command=(side, kind, action.removeprefix("align_")), target=target,
                         pos=data.body(target).xpos.copy(), q=motion.measured(joints))

    return execute


def mochi_session(sim, session, *, context):
    kinds, contacts, tray = context["kinds"], context["hand_contacts"], context["tray"]
    with Motion(sim, session, "right") as motion:
        if any(contacts(sim).values()) or tray_items(sim, kinds, tray, contacts):
            raise RuntimeError("deliver_mochi requires empty hands and an empty tray")
        available = [n for n in shelf_items(motion.data, context) if kinds[n] in context["mochi_flavors"]]
        pair = sorted(available, key=lambda n: motion.data.body(n).xpos[0])[:2]
        if len(pair) < 2:
            raise RuntimeError("Select at least two mochi in the shelf settings before deliver_mochi")

    execute = install(context, pair)

    def verify(sim, session):
        with Motion(sim, session, "left"):
            yield
            supported = tray_items(sim, kinds, tray, contacts)
            if supported != set(pair) or any(contacts(sim).values()):
                raise RuntimeError(f"Expected {pair} on tray, got {sorted(supported)}")
            return {"delivered": sorted(supported)}

    def action(step):
        if step == "verify_order":
            return verify
        phase, side, item = step.split("/")
        return partial(execute, side, kinds[item], phase)

    return pair, action


def deliver_mochi(sim, session, *, context):
    pair, action = mochi_session(sim, session, context=context)
    for step in mochi_steps(pair):
        yield from action(step)(sim, session)
