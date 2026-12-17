"""Main-thread adapter for the live twin. ROS never writes simulator object poses."""
from dataclasses import replace
from pathlib import Path
import os
import time
from uuid import uuid4
from camera_models import rgb_render_spec, sensor_rgb, wrist_lens
import numpy as np
from scipy.spatial.transform import Rotation

CAMERAS = ("zed2i_left", "left_wrist_rgb", "right_wrist_rgb")


class Adapter:
    def __init__(self, live):
        self.live = live
        sim = self.sim = live.sim
        m = sim.pipeline.solver.mj_model
        joints = m.actuator_trnid[:, 0]
        self.names = [m.joint(i).name.removeprefix("deux_") for i in joints]
        slots = [sim.model.joint_label.index("deux/"+n) for n in self.names]
        self.q = sim.model.joint_q_start.numpy()[slots]
        self.v = sim.model.joint_qd_start.numpy()[slots]
        self.limits = m.jnt_range[joints]
        self.rigs = {}
        self.delivery = None
        self.reset = live.resets
        self.last_seen = time.monotonic()
        self.clear()
        sim.last_pre_step_hooks.append(self.drive)

    def clear(self):
        self.aligned_targets = None
        self.arm = None
        self.velocity = None
        self.lift = 0

    def drive(self, sim):
        if self.live.script or self.live.resets != self.reset or time.monotonic()-self.last_seen>2:
            self.clear()
            self.reset = self.live.resets
        if self.aligned_targets is not None:
            sim.pipeline.control.joint_target_q.assign(self.aligned_targets)
        if self.arm is None and self.velocity is None and not self.lift: return
        ctrl = sim.pipeline.control.joint_target_q
        u = ctrl.numpy()
        dt = 1/sim.pipeline.control_hz
        if self.arm is not None:
            ids, times, points, start = self.arm
            t = sim.time-start+dt
            u[self.v[ids]] = [np.interp(t,times,col) for col in points.T]
        if self.velocity is not None:
            vel,received,wall = self.velocity
            if sim.time-received>1 or time.monotonic()-wall>1:
                self.velocity = None
            else:
                angle = sim.state.joint_q.numpy()[self.q[2]]
                dx,dy,w = vel
                c,s = np.cos(angle),np.sin(angle)
                u[self.v[:3]] = np.clip(u[self.v[:3]] + dt*np.array([c*dx-s*dy,s*dx+c*dy,w]),
                                         *self.limits[:3].T)
        if self.lift:
            speed = sim.model.joint_velocity_limit.numpy()[self.v[3]]
            u[self.v[3]] = np.clip(u[self.v[3]]+self.lift*speed*dt,*self.limits[3])
        ctrl.assign(u)

    def command(self, key, value):
        sim = self.sim
        self.aligned_targets = None
        if key=="release":
            self.clear()
            return
        if self.live.script: raise ValueError("GUI routine owns the controller")
        if key=="arm":
            names, times, points = value
            if not names or len(set(names))!=len(names) or not all(n in self.names and n.startswith("arm_") for n in names):
                raise ValueError("Invalid arm joint names")
            ids = [self.names.index(n) for n in names]
            times, points = np.asarray(times,float), np.asarray(points,float)
            if (times.ndim!=1 or len(times)==0 or points.shape!=(len(times),len(ids)) or
                not np.isfinite(times).all() or not np.isfinite(points).all() or
                times[0]<0 or np.any(np.diff(times)<=0) or np.any(points<self.limits[ids,0]) or np.any(points>self.limits[ids,1])):
                raise ValueError("Invalid trajectory positions, limits or timing")
            if times[0]>0:
                times=np.r_[0.,times]
                points=np.vstack([sim.state.joint_q.numpy()[self.q[ids]],points])
            self.arm = ids,times,points,sim.time
        elif key=="mobile":
            if len(value)!=3 or not np.isfinite(value).all(): raise ValueError("Invalid Twist")
            self.velocity = np.clip(value,-.5,.5),sim.time,time.monotonic()
        elif key=="lift":
            self.lift = {0:0,1:1,2:-1}[value]
        elif key in ("left","right") and value==2:
            self.live.session.arms[key].grip_request = 0.
        else:
            raise ValueError("Unsupported command")

    def follow(self, cmd):
        if cmd is None:
            return None
        live = self.live
        if cmd["session"] != self.session:
            return dict(error="Controller session changed or stopped", code=-1)
        serial = cmd["serial"]
        if serial is None:
            if cmd["abort"] or time.monotonic() - cmd["queued"] > 2:
                return dict(error=cmd["abort"] or "Expired goal", code=-1)
            if cmd["cancel"]:
                return dict(cancelled=True)
            if live.script or live.run_budget or self.arm is not None or self.lift or self.velocity is not None:
                return dict(error="Controller busy. Release existing control first.", code=-1)
            if "step" in cmd:
                routine, name = self._skill(cmd), "RunSimSkill"
            else:
                try:
                    self.command("arm", cmd["trajectory"])
                except ValueError as exc:
                    return dict(error=str(exc), code=-1)
                trajectory, self.arm = self.arm, None
                names, times, points = cmd["trajectory"]
                if len(names) == 7 and len(points) > 1 and times[0] == 0:
                    from manipulation import _check_path
                    from skill_runtime import arm_names
                    for side in ("left", "right"):
                        if names == arm_names(side):
                            if np.max(abs(self.sim.state.joint_q.numpy()[self.q[trajectory[0]]] - points[0])) > .05:
                                return dict(error="Stale trajectory start", code=-1)
                            try:
                                _check_path(live, side, np.asarray(points))
                            except ValueError as exc:
                                return dict(error=str(exc), code=-1)
                routine, name = self._follow(trajectory, cmd), "FollowJointTrajectory"
            self.feedback = {}
            self.durations = []
            self.handoff = cmd.get("handoff", False)
            self.cancel = False
            self.abort = ""
            self.renewed = time.monotonic()
            self.serial = live.start_script(routine, name=name, drives_page=True)
        else:
            if serial != getattr(self, "serial", None):
                return dict(error="Goal no longer owned", code=-1)
            ended = live.ended.get(serial)
            if ended:
                if ended["how"] == "finished":
                    return dict(ended["result"], durations=self.durations)
                return dict(error=ended.get("error") or ended["how"], code=-1, durations=self.durations)
            if not live.script or live.script_meta[id(live.script[0])]["serial"] != serial:
                return dict(error="Goal interrupted", code=-1)
            self.handoff = cmd.get("handoff", False)
            self.cancel |= cmd["cancel"]
            self.abort = self.abort or cmd["abort"]
            now = time.monotonic()
            if now - self.renewed <= 2:
                self.renewed = now
        return dict(serial=self.serial, **self.feedback)

    def _skill(self, cmd):
        from handoff import ToolStopped
        from skill_runtime import bind

        live = self.live
        step = cmd["step"]
        if step in ("delivery/snapshot", "delivery/mochi_snapshot"):
            if step == "delivery/mochi_snapshot":
                from package_tools import mochi_session
                snapshot, action = mochi_session(live.sim, live.session, context=live.ns["package_context"])
            else:
                from delivery import delivery_session
                snapshot, action = delivery_session(live.sim, live.session, context=live.ns["delivery_context"])
            self.delivery = (cmd["plan_id"], self.session, action)
            return dict(value=snapshot)
        if step.startswith("delivery/"):
            if not self.delivery or self.delivery[:2] != (cmd["plan_id"], self.session):
                raise RuntimeError("Stale delivery context")
            action = self.delivery[2](step.removeprefix("delivery/"))
            routine = action(live.sim, live.session)
        else:
            routines = live.routines()
            gui = getattr(live, "remote_gui", None)
            local = gui is not None and gui["plan_id"] == cmd["plan_id"]
            skill = bind(step, routines, gui=local)
            routine = skill.run(live, routines, lambda: self.handoff or self.cancel or bool(self.abort))
        live.skill_durations = self.durations
        live.remote_skill = self.serial
        try:
            while True:
                if self.cancel:
                    return dict(cancelled=True)
                if self.abort or time.monotonic() - self.renewed > 2:
                    return dict(error=self.abort or "Lost bridge", code=-1)
                try:
                    value = next(routine)
                except StopIteration as done:
                    # Preserve the pre-grasp finger shape between independent GUI/plan steps.
                    if step.startswith(("align_pick/", "align_place/")):
                        self.aligned_targets = live.sim.pipeline.control.joint_target_q.numpy().copy()
                    return dict(value=done.value)
                except ToolStopped:
                    if not self.handoff:
                        raise
                    return dict(handoff=True)
                request = getattr(live, "async_request", None)
                self.feedback = dict(runtime={"operation": request["kind"]} if request else {})
                yield value
        finally:
            try:
                routine.close()
            finally:
                live.remote_skill = None
                del live.skill_durations

    def _follow(self, trajectory, cmd):
        from motion_primitives import Motion

        ids, times, points, start = trajectory
        sim = self.sim
        with Motion(sim, self.live.session, "right") as motion:
            while True:
                elapsed = sim.time - start
                actual = sim.state.joint_q.numpy()[self.q[ids]]
                if self.cancel:
                    return dict(cancelled=True)
                if self.abort:
                    return dict(error=self.abort, code=-1)
                if time.monotonic() - self.renewed > 2 or not np.isfinite(actual).all():
                    return dict(error="Lost bridge or joint feedback", code=-1)
                desired = np.array([np.interp(elapsed, times, col) for col in points.T])
                self.feedback = dict(elapsed=elapsed, actual=actual.tolist(), desired=desired.tolist())
                if elapsed > times[-1]:
                    if np.all(abs(actual - points[-1]) <= cmd["tolerance"]):
                        return {}
                    if elapsed > times[-1] + cmd["grace"]:
                        return dict(error="Goal position tolerance exceeded", code=-5)
                values = motion.ctrl.numpy()
                values[self.v[ids]] = desired
                motion.ctrl.assign(values)
                yield

    def exchange(self, commands, cameras, buffer):
        self.last_seen = time.monotonic()
        if self.reset!=self.live.resets:
            self.clear()
            self.reset=self.live.resets
        errors = []
        for key,val in commands:
            try: self.command(key,val)
            except (ValueError,KeyError) as exc: errors.append(f"{key}: {exc}")
        sim = self.sim
        state = sim.state
        bodies = state.body_q.numpy()
        def pose(name): return bodies[sim.model.body_label.index("deux/"+name)]
        base = pose("base_link")
        inv = Rotation.from_quat(base[3:]).inv()
        ee = {}
        for side in ("left","right"):
            wrist = pose(side+"_arm_hand")
            ee[side] = np.r_[inv.apply(wrist[:3]-base[:3]),(inv*Rotation.from_quat(wrist[3:])).as_quat()].tolist()
        calibration = {}
        distortion = {}
        for i in cameras:
            name=CAMERAS[i]
            if name not in self.rigs:
                cam=replace(sim._camera_for(name),channels=("rgb","depth") if i==0 else ("rgb",))
                self.rigs[name]=cam,sim.make_renderer("gl",cameras=[rgb_render_spec(cam)],msaa=0)
            cam,rig=self.rigs[name]
            frame=rig.render(state)[name]
            frame["rgb"] = sensor_rgb(cam, frame["rgb"][..., :3])
            for field,data in frame.items():
                if field in ("rgb","depth"): np.asarray(data).tofile(Path(buffer)/(name+field))
            k = cam.intrinsics.copy()
            if i:
                focal, k1, k2 = wrist_lens()
                k[0, 0] = k[1, 1] = focal
                distortion[name] = [k1, k2, 0., 0.]
            calibration[name] = k.ravel().tolist()
        current = self.live.script_meta.get(id(self.live.script[0]),{}) if self.live.script else {}
        tool = dict(running={k:current[k] for k in ("serial","name","steps") if k in current},
                    last=self.live.last_script)
        return dict(tool=tool,time=sim.time,names=self.names,q=state.joint_q.numpy()[self.q].tolist(),
                    v=state.joint_qd.numpy()[self.v].tolist(),ee=ee,distortion=distortion,calibration=calibration,errors=errors)

adapter=None
def submit_gui(live, name):
    remote = getattr(live, "remote_manager", None)
    if live.script or getattr(live, "remote_gui", None):
        return {"ok": False, "error": "Executor busy."}
    if not remote or remote.get("state") != "idle" or time.monotonic()-remote["received"] > 1:
        return {"ok": False, "error": "Independent manager busy or unavailable."}
    plan_id = "gui-" + uuid4().hex
    live.remote_gui = dict(plan_id=plan_id, steps=[name], sent=time.monotonic(),
                           episode=remote["episode"], revision=remote["revision"],
                           session=[os.getpid(), live.generation, live.resets])
    return {"ok": True, "playing": name, "plan_id": plan_id}


def exchange(live, commands, cameras, buffer, goal=None, manager=None):
    global adapter
    if adapter is None or adapter.sim is not live.sim:
        if adapter is not None:
            for _,rig in adapter.rigs.values():rig.close()
            adapter.sim.last_pre_step_hooks.remove(adapter.drive)
        adapter=Adapter(live)
    adapter.session = [os.getpid(), live.generation, live.resets]
    commands = [(key, value) for key, value, session in commands if session == adapter.session]
    sample = adapter.exchange(commands, cameras, buffer)
    worker = getattr(live, "planner_worker", None)
    if worker:
        sample["tool"]["planner"] = worker.status()
    live.remote_manager = manager
    if adapter.delivery and manager and (manager.get("plan_id") != adapter.delivery[0]
                                         or manager["state"] not in ("running", "preempting")):
        adapter.delivery = None
    panel = getattr(getattr(live, "session", None), "host_widgets", {}).get("task_panel")
    if panel:
        sample["revision_request"] = panel.take(manager, adapter.session)
    gui = getattr(live, "remote_gui", None)
    if gui:
        if not manager or gui["episode"] != manager.get("episode") or gui["session"] != adapter.session:
            live.remote_gui = None
        elif manager.get("plan_id") == gui["plan_id"]:
            if manager["state"] not in ("pending", "running", "preempting"):
                live.remote_gui = None
        elif time.monotonic() - gui["sent"] > 2:
            live.remote_gui = None
            live.last_error = "Manager did not accept GUI plan"
        else:
            sample["tool"]["gui"] = gui
    sample.update(session=adapter.session, goal=adapter.follow(goal))
    return sample

def start_tool(live,name):
    if live.script: return dict(ok=False,error="Tool already running")
    if adapter is None or adapter.sim is not live.sim: return dict(ok=False,error="Simulator reconnecting")
    from skill_runtime import bind, execute
    from tool_catalog import TOOLS
    routines = live.routines()
    skill = bind(name, routines)

    def run():
        result = yield from execute(skill.run(live, routines, stopping=None))
        if TOOLS[name].action in ("align_pick", "align_place"):
            # A new ROS service call can arrive many GUI ticks after alignment.
            adapter.aligned_targets = live.sim.pipeline.control.joint_target_q.numpy().copy()
        return result

    serial = live.start_script(run(), name=name, drives_page=True)
    return dict(ok=True, playing=name, serial=serial, pid=os.getpid())
