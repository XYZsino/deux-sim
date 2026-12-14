"""Main-thread adapter for the live twin. ROS never writes simulator object poses."""
from dataclasses import replace
from pathlib import Path
import os
import time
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
        self.reset = live.resets
        self.last_seen = time.monotonic()
        self.clear()
        sim.last_pre_step_hooks.append(self.drive)
        live.clear_ros_control = self.clear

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
def exchange(live, commands, cameras, buffer, sent_at=None):
    global adapter
    if sent_at is not None and sent_at <= getattr(live, "control_cutoff", 0):
        commands = []
    if adapter is None or adapter.sim is not live.sim:
        if adapter is not None:
            for _,rig in adapter.rigs.values():rig.close()
            adapter.sim.last_pre_step_hooks.remove(adapter.drive)
        adapter=Adapter(live)
    return adapter.exchange(commands,cameras,buffer)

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
