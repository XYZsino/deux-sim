"""Instruction-conditioned demonstration retrieval for the DEUX pickup counter."""
import json
from handoff import settle
from pathlib import Path

import mujoco
import numpy as np
from robosimstudio.solvers.motion.gripper import Gripper

DATA = Path(__file__).parent / "skills"


class HeldGripper(Gripper):
    """Make the demonstrated finger targets the closed end of the panel slider until release."""

    def __init__(self, panel, targets):
        previous = panel.gripper
        self.original = previous.original if isinstance(previous, HeldGripper) else previous
        self.panel = panel
        super().__init__(previous.model, previous.coords, open_q=previous.open_q,
                         closed_q=targets[previous.coords], span=previous.span,
                         width_coords=previous.width_coords)
        self.command = 1.

    def apply(self, joint_target_q):
        super().apply(joint_target_q)
        if self.command == 0.:
            self.original.command = 0.
            self.panel.gripper = self.original


def held_objects(live, side):
    contacts = live.ns["hand_contacts"](live.sim)[side]
    holding = isinstance(live.session.arms[side].gripper, HeldGripper)
    if (holding and len(contacts) != 1) or (contacts and not holding):
        raise ValueError("Cannot plan from an unconfirmed grasp or hand contact")
    return contacts


def yaw(body):
    return np.arctan2(body.xmat[3], body.xmat[0])


def angle_delta(a, b):
    return np.arctan2(np.sin(a-b), np.cos(a-b))


def catalog():
    bank = {}
    for meta in json.loads((DATA / "index.json").read_text()):
        entry = (DATA/meta["file"], np.array(meta["pos"]), np.deg2rad(meta["yaw"]), meta)
        bank.setdefault((meta["side"], meta["target"].split("_")[0]), []).append(entry)
    return bank


def install(bank, origin, height, contacts, objects, demo_y_offsets=None, *, shelf_center_y=None):
    if shelf_center_y is None:
        shelf_center_y = origin[1]
    ready = {}

    def execute(side, kind, align, sim, session, stopping=None):
        solver = sim.pipeline.solver
        m, d = solver.mj_model, solver.mj_data
        if sim.step_count == 0:
            # Reset restores Newton state before MuJoCo refreshes poses and contacts.
            ready.clear()
            solver._update_mjc_data(d, sim.model, sim.state)
            d.qacc_warmstart[:] = 0
            mujoco.mj_forward(m, d)
        command = (side, kind)
        entries = bank[command]
        panels = list(session.arms.values())
        interval = solver.update_data_interval
        suspended = [p.suspended for p in panels]
        hz = sim.pipeline.control_hz
        ctrl = sim.pipeline.control.joint_target_q
        names = entries[0][3]["joint_names"]
        dofs = sim.model.joint_qd_start.numpy()[[sim.model.joint_label.index("deux/"+n.removeprefix("deux_")) for n in names]]
        values = ctrl.numpy().copy()
        try:
            solver.update_data_interval = 0
            for panel in panels:
                panel.suspended = True
            if align:
                ready.clear()
                if any(contacts(sim).values()):
                    raise RuntimeError("Release held objects before aligning.")
                candidates = []
                for name in objects:
                    if name.split("_")[0] != kind: continue
                    pos = d.body(name).xpos
                    x, _, z = pos - origin
                    if .44 < x < .81 and abs(pos[1] - shelf_center_y) < 1 and abs(z-height) < .02:
                        candidates.append(name)
                if not candidates:
                    raise RuntimeError("No matching object on the pickup shelf.")
                wrist = d.body("deux_"+side+"_arm_hand").xpos
                target = min(candidates,key=lambda n:np.linalg.norm(d.body(n).xipos-wrist))
                body = d.body(target)
                pos, angle = body.xpos.copy(), yaw(body)
                # Translate a demonstrated shelf pose for instances in the extended shelf slots.
                reference = pos[:2].copy()
                if demo_y_offsets:
                    reference[1] -= demo_y_offsets.get(target, 0.)
                def score(entry):
                    _, xyz, a, _ = entry
                    return np.linalg.norm(xyz[:2]-reference) + (4*abs(angle_delta(angle,a)) if kind=="gopizza" else 0)
                folder, xyz, _, meta = min(entries,key=score)
                with np.load(folder) as steps:
                    actions = steps["action"].copy()
                    expected = steps["joint_q"][0].copy()
                shift = pos[:2]-xyz[:2]
                actions[:,:2] += shift
                expected[:2] += shift
                def interpolate(goal):
                    start = values[dofs].copy()
                    delta = goal-start
                    duration = max(1.5,4*np.linalg.norm(delta[:2]),3*abs(delta[2]),8*abs(delta[3]),np.max(abs(delta[4:32]))*1.5)
                    frames = int(np.ceil(duration*hz))
                    for k in range(frames+int(hz)):
                        if stopping and stopping():
                            yield from settle(sim, contacts)
                        u = min(1.,(k+1)/frames)
                        values[dofs] = start+delta*(u*u*(3-2*u))
                        values[dofs[3]] = start[3] + delta[3]*u
                        ctrl.assign(values)
                        yield

                if np.linalg.norm(values[dofs[:2]]-expected[:2]) > .8:
                    # Leave the delivery table before lowering the arms to shelf height.
                    transit = values[dofs].copy()
                    transit[:2] = [-.26, 0]
                    yield from interpolate(transit)
                    transit = actions[0].copy()
                    transit[0] = -.26
                    yield from interpolate(transit)
                if abs(expected[1]) > .78:
                    # At the outer pickup slots the fingertips otherwise catch the shelf lip.
                    retreat = values[dofs].copy()
                    retreat[0] = -.26
                    retreat[3] += .12
                    yield from interpolate(retreat)
                    above = actions[0].copy()
                    above[3] += .12
                    yield from interpolate(above)
                yield from interpolate(actions[0])
                q = d.qpos[m.jnt_qposadr[m.actuator_trnid[:,0]]]
                if np.max(abs(q[:4]-expected[:4]))>.015 or np.max(abs(q[4:32]-expected[4:32]))>.10:
                    errors = {name: round(float(q[i]-expected[i]), 3)
                              for i, name in enumerate(names[:32])
                              if abs(q[i]-expected[i]) > (.015 if i < 4 else .10)}
                    raise RuntimeError(f"Robot missed {folder.stem} start pose: {errors}")
                if np.linalg.norm(body.xpos-pos)>.004 or any(contacts(sim).values()):
                    raise RuntimeError("Object moved or was contacted during alignment.")
                ready.update(command=command,target=target,pos=pos,angle=angle,actions=actions,expected=expected)
                print(f"Aligned {target} using {folder.stem}")
            else:
                if ready.get("command") != command:
                    raise RuntimeError("Run Align for the same instruction first.")
                plan = ready.copy()
                ready.clear()
                target, pos = plan["target"], plan["pos"]
                q = d.qpos[m.jnt_qposadr[m.actuator_trnid[:,0]]]
                body = d.body(target)
                if (np.linalg.norm(body.xpos-pos)>.004 or
                    (kind=="gopizza" and abs(angle_delta(yaw(body),plan["angle"]))>.035) or
                    np.max(abs(q[:4]-plan["expected"][:4]))>.015 or
                    np.max(abs(q[4:32]-plan["expected"][4:32]))>.10):
                    raise RuntimeError("Starting pose changed. Align again.")
                actions = plan["actions"]
                # Zero-order hold preserves the 30 Hz demonstration timing on the live clock.
                touched = False
                held = 0
                for k in range(int(np.ceil(len(actions)*hz/30))):
                    if stopping and stopping() and not touched and not any(contacts(sim).values()):
                        yield from settle(sim, contacts)
                    values[dofs] = actions[min(int(k*30/hz),len(actions)-1)]
                    ctrl.assign(values)
                    yield
                    touching = contacts(sim)
                    if touching["left" if side=="right" else "right"] or set(touching[side])-{target}:
                        raise RuntimeError("Contact with an unintended object.")
                    touched |= target in touching[side]
                    held = held+1 if body.xpos[2]-pos[2]>.045 and target in touching[side] else 0
                if held < round(.5*hz):
                    raise RuntimeError(f"Unstable grasp of {target}.")
                panel = session.arms[side]
                panel.gripper = HeldGripper(panel, values)
                panel.grip_request = 1.
                print(f"Picked {target} with {side} hand; lift {body.xpos[2]-pos[2]:.3f} m")
        finally:
            solver.update_data_interval = interval
            for panel, prior in zip(panels,suspended):
                panel.aim(*panel.ik.ee_pose(sim.state),moving=False)
                panel.suspended = prior

    return execute
