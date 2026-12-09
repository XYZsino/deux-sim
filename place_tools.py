"""Place a physically grasped DEUX item on the delivery tray."""
from functools import partial
from handoff import settle

import mujoco
import numpy as np

from pick_tools import HeldGripper, OBJECTS


def install(origin, route, tray, contacts):
    aligned = {}
    center = np.array(tray[:2])
    heading = np.deg2rad(tray[2])

    def execute(side, kind, align, sim, session, stopping=None):
        solver = sim.pipeline.solver
        model, data = solver.mj_model, solver.mj_data
        if sim.step_count == 0:
            aligned.clear()
            solver._update_mjc_data(data, sim.model, sim.state)
            mujoco.mj_forward(model, data)
        touching = contacts(sim)
        if len(touching[side]) != 1 or touching[side][0].split("_")[0] != kind:
            raise RuntimeError(f"The {side} hand must be holding {kind}.")
        target = touching[side][0]
        body = data.body(target)
        floor = next(i for i in range(model.ngeom) if model.geom(i).name.startswith("tray_floor_"))
        def supported():
            return any(c.dist <= 0 and floor in c.geom and body.id in model.geom_bodyid[c.geom]
                       for c in data.contact)

        hz = sim.pipeline.control_hz
        ctrl = sim.pipeline.control.joint_target_q
        values = ctrl.numpy().copy()
        labels = sim.model.joint_label
        axes = sim.model.joint_qd_start.numpy()[[labels.index("deux/"+n) for n in
                ("cafe_base_x","cafe_base_y","cafe_base_yaw","lift_joint")]]
        panel = session.arms[side]
        finger = panel.gripper
        panels = list(session.arms.values())
        previous = [p.suspended for p in panels]
        interval = solver.update_data_interval
        def move(indices, goal, seconds, check=True, interruptible=True):
            start = values[indices].copy()
            delta = np.asarray(goal)-start
            for t in np.linspace(0,1,max(2,int(np.ceil(seconds*hz)))):
                if check and interruptible and stopping and stopping():
                    yield from settle(sim, contacts, side, target)
                values[indices] = start+delta*(t*t*(3-2*t))
                ctrl.assign(values)
                yield
                if check and target not in contacts(sim)[side]:
                    raise RuntimeError(f"Lost {target} before placement.")
        def drive(xy):
            goal = xy-origin[:2]
            yield from move(axes[:2],goal,max(.4,np.linalg.norm(goal-values[axes[:2]])*5))

        try:
            solver.update_data_interval = 0
            for p in panels: p.suspended = True
            if align:
                aligned.clear()
                pickup_lift = values[axes[3]]
                radial = body.xpos[:2]-origin[:2]-values[axes[:2]]
                approach = center-route[-1]
                dock_yaw = values[axes[2]]+np.arctan2(approach[1],approach[0])-np.arctan2(radial[1],radial[0])
                if kind == "gopizza" and not getattr(finger, "transport_pose", False):
                    # Turn the flat box edge-up for transport to reduce its cantilever load.
                    wrist = panel.ik.arm_dofs[-3:]
                    indices = [*finger.coords,*wrist]
                    change = np.array([-.0166,-.1882,.1203,.0051,-.0659,.0388,-.1995,1.685,-.10,.082])
                    if side == "right":
                        change = [-.023713,.305967,-.045077,.155190,.090811,-.057835,.174741,-1.829119,-.460404,-.078187]
                    goal = values[indices]+change
                    yield from move(indices,goal,1.2,interruptible=False)
                    panel.gripper = HeldGripper(panel,values)
                    panel.gripper.transport_pose = True
                    panel.grip_request = 1.
                # Keep the carrying wrist above the counter as the base backs away.
                yield from drive(np.array([route[1][0],origin[1]+values[axes[1]]]))
                yield from move(axes[2],dock_yaw,5)
                yield from drive(route[-1])
                occupied = [data.body(n).xpos[:2].copy() for n in OBJECTS if n!=target
                            and np.linalg.norm(data.body(n).xpos[:2]-center)<.25]
                long_axis = np.array([np.cos(heading),np.sin(heading)])
                spots = [center] if not occupied else [center+s*long_axis for s in (-.08,.08)]
                goal = max(spots,key=lambda p:min((np.linalg.norm(p-o) for o in occupied),default=1))
                if any(np.linalg.norm(goal-o)<(.14 if kind=="gopizza" else .09) for o in occupied):
                    raise RuntimeError("No clear landing spot on the tray.")
                for _ in range(5):
                    if np.linalg.norm(goal-body.xpos[:2]) < .008: break
                    yield from drive(origin[:2]+values[axes[:2]]+goal-body.xpos[:2])
                    yield from move(axes[:2],values[axes[:2]],.35)
                if np.linalg.norm(goal-body.xpos[:2])>.015:
                    raise RuntimeError("Object missed the tray approach.")
                if kind == "gopizza":
                    yield from move(axes[3],pickup_lift-.30,3)
                aligned.update(side=side,target=target,hover=body.xpos.copy(),goal=goal)
            else:
                if (aligned.get("target")!=target or aligned.get("side")!=side or
                    np.linalg.norm(body.xpos-aligned["hover"])>.025):
                    raise RuntimeError("Run Align for this placement first.")
                aligned.clear()
                for _ in range(int(12*hz)):
                    if supported(): break
                    if target not in contacts(sim)[side]:
                        raise RuntimeError("Grip lost while lowering.")
                    if stopping and stopping():
                        yield from settle(sim, contacts, side, target)
                    values[axes[3]] -= .045/hz
                    if values[axes[3]] < model.joint("deux_lift_joint").range[0]:
                        raise RuntimeError("Tray is below lift travel.")
                    ctrl.assign(values)
                    yield
                if not supported(): raise RuntimeError("Tray support not reached.")
                yield from move(finger.coords,finger.open_q,.65,False)
                panel.grip_request = 0.
                direction = np.array([np.cos(values[axes[2]]),np.sin(values[axes[2]])])
                yield from move(axes[:2],values[axes[:2]]-.13*direction,1.4,False)
                yield from move(axes[3],values[axes[3]]+.12,2,False)
                stable = 0
                last_pos = body.xpos.copy()
                for _ in range(round(3*hz)):
                    yield
                    resting = supported() and target not in contacts(sim)[side] and np.linalg.norm(body.xpos-last_pos)<.0005
                    stable = stable+1 if resting else 0
                    if stable >= round(.5*hz): break
                    last_pos = body.xpos.copy()
                else:
                    raise RuntimeError(f"{target} did not remain released on the tray.")
                print(f"Placed {target} with {side} hand on tray.")
        finally:
            solver.update_data_interval = interval
            for p, prior in zip(panels,previous):
                p.aim(*p.ik.ee_pose(sim.state),moving=False)
                p.suspended = prior

    return {prefix+f"Place the {word} on the tray with your {side} hand.":
            partial(execute,side,kind,align)
            for prefix,align in (("Align: ",True),("",False))
            for kind,word in (("gopizza","pizza"),("cola","coke")) for side in ("left","right")}
