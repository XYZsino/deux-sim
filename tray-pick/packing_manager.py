"""One active pack_item and at most one speculative plan in the DEUX manager."""
from pathlib import Path
import sys
import time

import numpy as np

from depth_mapping import build_grid, pick_changed
from sensor_skills import ground, plan
from tray_perception import refresh_pick

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2"))
from deux_execution import DeuxExecution
from plan_executor import sync_skill_list
from planner_worker import PlannerWorker
from skill_runtime import Skill


class ItemPlanner:
    """Lives in the CUDA worker. Only static calibration and observations cross the pipe."""
    def __init__(self, model, poses, camera, depth):
        self.model, self.poses = model, poses
        self.camera, self.depth = camera, depth
        self.grid = None

    def __call__(self, snapshot):
        joints, packed, poses = snapshot
        trace, stats = [], {}
        start = time.perf_counter()
        if self.depth is not None and self.grid is None:
            data, _ = ground(self.model, joints, poses)
            self.grid, stats = build_grid(self.depth, self.camera, self.model, data)
            stats["seconds"] = time.perf_counter()-start
        commands, placements, _ = plan(self.model, joints, poses, trace, depth_grid=self.grid,
                                        packed_poses=packed)
        return dict(commands=commands, placements=placements, packed=packed, attempts=trace,
                    map=stats, seconds=time.perf_counter()-start)


class PackingDriver:
    """Simulation SkillDriver. All control, sensor checks and journal writes stay on tick()."""
    goal_pending = handoff = False

    def __init__(self, worker, read_joints, play, sources, camera, depth, report):
        self.worker, self.read_joints, self.play = worker, read_joints, play
        model = worker.item_planner.model
        names = [model.joint(i).name for i in model.actuator_trnid[:, 0]]
        self.axes = [names.index("deux_lift_joint"), *(names.index(f"deux_arm_r_joint{i}") for i in range(1, 8))]
        self.sources, self.camera = sources, camera
        self.baseline = dict.fromkeys(sources, depth)
        self.poses = {}
        for kind in ("bread", "mochi"):
            slots = [name for name in sources if name.startswith(kind+"_")]
            poses = [p for p in worker.item_planner.poses if p["kind"] == kind]
            self.poses.update(zip(slots, poses, strict=True))
        self.latest = depth
        self.report = report
        self.durations = []
        self.packed = {}
        self.next_plan = self.motion = None
        report.update(items=[], wait_s=0., plan_s=0.)

    def status(self):
        return dict(mode="standby", teleop="off", control_owned=True,
                    feedback_fresh=bool(np.isfinite(self.read_joints()).all()))

    def bind(self, step, *, gui, revision):
        if step != "pack_item":
            raise ValueError("The tray driver only accepts pack_item")
        return Skill(step, {})

    def schedule(self, index, joints, packed):
        token = (*self.owner, index)
        future, cancel = self.worker.submit_item(token, (joints.copy(), packed.copy(), list(self.poses.values())))
        self.next_plan = token, future, cancel, joints.copy()

    def start_skill(self, skill, plan_id):
        self.owner = (self.manager.episode, plan_id, self.manager.revision)
        index = len(self.packed)
        self.wait_start = time.perf_counter()
        self.replanned = False
        if self.next_plan is None:
            self.schedule(index, self.read_joints(), self.packed)
        return (*self.owner, index)

    def stop(self):
        if self.next_plan:
            _, future, cancel, _ = self.next_plan
            cancel.set()
            future.cancel()
            self.next_plan = None
        if self.motion is not None:
            self.motion.close()
            self.motion = None
        return True

    def finished(self, goal):
        if self.motion is None:
            token, future, _, predicted = self.next_plan
            if token != goal or self.manager.revision != token[2]:
                raise RuntimeError("Superseded packing result")
            if not future.done():
                return False
            try:
                item = future.result()
            except (ValueError, RuntimeError, TimeoutError):
                self.report["failed_wait_s"] = time.perf_counter()-self.wait_start
                raise
            self.next_plan = None
            self.report["attempts"].extend(item["attempts"])
            self.report["plan_s"] += item["seconds"]
            if item["map"]:
                self.report["map"] = item["map"]
            name, = item["placements"]
            if name in self.packed or set(item["packed"]) != {*self.packed, name}:
                raise RuntimeError("Invalid package transition")
            changed = self.packed and pick_changed(self.baseline[name], self.latest, self.camera, self.sources[name])
            if changed:
                self.report["stage"] = "pickup_changed"
                pose = refresh_pick(self.latest, self.camera, name, self.sources[name])
                self.poses[name] = pose
                self.sources[name] = pose["xyz"]
                self.baseline[name] = self.latest
                self.report.setdefault("relocated", {})[name] = pose
                self.report["stage"] = "plan"
            actual = self.read_joints()
            # Wheel angles are not position targets. Finger opening is checked at release.
            drift = float(np.max(abs(actual[self.axes]-predicted[self.axes])))
            if changed or drift > .05:
                if self.replanned:
                    raise RuntimeError("Unstable start joints")
                self.replanned = True
                corrected = predicted.copy()
                corrected[self.axes] = actual[self.axes]
                self.schedule(len(self.packed), corrected, self.packed)
                return False
            commands = item["commands"]
            wait = time.perf_counter()-self.wait_start
            if self.packed:
                self.report["wait_s"] += wait
            else:
                self.report["first_plan_s"] = wait
            self.result = dict(target=name, plan_s=item["seconds"], wait_s=wait, drift=drift,
                               replanned=self.replanned, frames=len(commands))
            self.report["items"].append(self.result)
            self.report["placements"].update(item["placements"])
            self.prediction = item["packed"]
            self.motion = self.play(commands, [name])
            if len(self.prediction) < len(self.sources):
                self.schedule(len(self.prediction), commands[-1], self.prediction)
            active = self.manager.plan_status
            active.update(target=name, lookahead=self.next_plan is not None, wait_s=wait)
            self.manager.save(active, event="item_ready")
        try:
            next(self.motion)
        except StopIteration as done:
            self.latest = done.value
            self.motion = None
            self.packed = self.prediction
            return True
        return False


def execute_items(driver, directory):
    execution = DeuxExecution(driver, directory)
    manager = driver.manager = execution.manager
    try:
        ok, reason = sync_skill_list(manager, manager.episode, "deux", "packing", 0, "execute_list",
                                     ["pack_item"]*len(driver.sources))
        if not ok:
            raise RuntimeError(reason)
        while execution.active:
            execution.tick()
            if driver.motion is None and execution.active:
                time.sleep(.002)
        if manager.plan_status["state"] != "succeeded":
            raise RuntimeError(manager.plan_status["state"])
    finally:
        if execution.active:
            execution.stop("trial closed")
        driver.stop()
        driver.report["manager"] = manager.plan_status
        if manager.db is not None:
            manager.db.close()
