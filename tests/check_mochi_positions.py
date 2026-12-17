"""Check shelf positions or use --mixed to test both idle hands beside pizza, cans and a bread bag."""
import contextlib
import itertools
import json
import multiprocessing
import os
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import mujoco as mj
import numpy as np

os.environ.pop("DEUX_ORDER_FILE", None)
os.environ.pop("DEUX_ORDER_SEED", None)
mixed = "--mixed" in sys.argv
stock = {"mochi_blueberry": 1}
if mixed:
    stock.update(gopizza=2, cola=2, breadbag=1, mochi_tangerine=1, mochi_caramel=1, mochi_choco_banana=1)
os.environ["DEUX_DISPLAY_COUNTS"] = json.dumps(stock)

from cap_harness.validation.model import ValidationCase, ValidationPlan
from cap_harness.validation.runner import run_plan

import scene
from pick_tools import Gripper
import package_tools

TARGET = "mochi_tangerine" if mixed else "mochi_blueberry"
XS = [5.51, 5.54, 5.59, 5.64, 5.68, 5.69, 5.70]
YS = [-8.70, -8.84, -9.10, -9.35, -9.62, -9.90, -10.20, -10.50, -10.75, -10.86]


def trial(case):
    try:
        return pick(case)
    except RuntimeError as exc:
        return dict(case=case, program_ok=False, task_success=False, error=str(exc))


def pick(case):
    x, y, side, delay = case
    data = mj.MjData(model)
    data.qpos[:model.nu] = home
    data.ctrl[:] = home
    data.joint(model.body(TARGET).jntadr[0]).qpos[:2] = [x, y]
    if mixed:
        # The front package has already left the shelf when the second pickup starts.
        data.joint(model.body("mochi_blueberry").jntadr[0]).qpos[:3] = [4.61, -8.42, .04]
    panels = {}
    for hand, sign in (("right", 1), ("left", -1)):
        arm = np.array([model.joint(f"deux_arm_{hand[0]}_joint{i}").dofadr[0] for i in range(1, 8)])
        fingers = arm + 7
        open_q = sign * np.array([0, 0, 0, .3, .2, -.3, -.2])
        data.qpos[fingers] = data.ctrl[fingers] = open_q
        grip = Gripper(NS(device="cpu"), fingers, open_q=open_q)
        panels[hand] = NS(ik=NS(arm_dofs=arm, ee_pose=lambda state: ()), aim=lambda **kw: None,
                          gripper=grip, suspended=False)
    ctrl = NS(numpy=lambda: data.ctrl.astype(np.float32), assign=lambda q: data.ctrl.__setitem__(slice(None), q))
    solver = NS(mj_model=model, mj_data=data, update_data_interval=0)
    sim = NS(step_count=1, state=None, model=index, pipeline=NS(solver=solver, control_hz=hz,
             control=NS(joint_target_q=ctrl)))
    session = NS(arms=panels)
    mj.mj_step(model, data, nstep=round(.6/model.opt.timestep))
    body = data.body(TARGET)
    start = body.xpos.copy()
    neighbours = {name: data.body(name).xpos.copy() for name in scene.kinds if name != TARGET}
    execute = package_tools.install(scene.package_context)
    moving = np.r_[panels[side].ik.arm_dofs, panels[side].gripper.coords]
    fixed = np.delete(np.arange(model.nu), moving)
    def step(count, phase):
        if not mixed:
            mj.mj_step(model, data, nstep=count)
            return
        for _ in range(count):
            mj.mj_step(model, data)
            for contact in data.contact:
                if contact.dist > 0:
                    continue
                a, b = model.geom_bodyid[contact.geom]
                for link, other in ((a, b), (b, a)):
                    name = model.body(link).name
                    if not name.startswith(("deux_left_", "deux_right_")):
                        continue
                    obj = model.body(other).name
                    if other == 0 or obj in scene.kinds:
                        assert (phase == "pick" and obj == TARGET
                                and name.startswith(f"deux_{side}_hand_")), (case, phase, name, obj)

    with open(os.devnull, "w") as sink, contextlib.redirect_stdout(sink):
        for phase in ("align_pick", "pick"):
            locked = data.ctrl.copy()
            frames = 0
            for _ in execute(side, TARGET, phase, sim, session):
                if phase == "pick":
                    assert np.array_equal(data.ctrl[fixed], locked[fixed]), case
                    frames += 1
                step(round(1/hz/model.opt.timestep), phase)
            if phase == "align_pick":
                assert not any(scene.hand_contacts(sim).values()), case
                step(round(delay/model.opt.timestep), phase)
    step(round(1.5/model.opt.timestep), "pick")
    for name, pos in neighbours.items():
        assert np.linalg.norm(data.body(name).xpos - pos) < .004, (case, name)
    lift = float(body.xpos[2] - start[2])
    return dict(case=case, seconds=frames/hz, lift_m=lift, program_ok=0 < frames <= 4*hz,
                task_success=lift >= .08 and scene.hand_contacts(sim)[side] == [TARGET])


def write_outcome(argv, env):
    # ASPIRE supplies the case index. Physics runs in parallel before scoring.
    seed = int(argv[argv.index("--seed") + 1])
    root = Path(argv[argv.index("--output-root") + 1])
    (root / "outcome.json").write_text(json.dumps(results[seed]))
    return 0


if __name__ == "__main__":
    built = scene.scene.build(control_mode="joint_position")
    model = built.pipeline.solver.mj_model
    home = built.pipeline.control.joint_target_q.numpy()[:model.nu].copy()
    hz = built.pipeline.control_hz
    starts = built.model.joint_qd_start.numpy().copy()
    index = NS(joint_label=built.model.joint_label, joint_qd_start=NS(numpy=lambda: starts))
    assert np.array_equal(model.actuator_trnid[:,0], np.arange(model.nu))
    # Freeze the original reachable set so a newly blocked dock fails the test.
    cases = [(x, y, side, delay)
             for x, y, side, delay in itertools.product(XS, YS, ("right", "left"), (.06, .5))
             if not (side == "right" and y == -8.70 and x in (5.51, 5.54))]
    if mixed:
        cases = list(itertools.product([5.64], [-9.10], ("right", "left"), (.06, .5)))
    with multiprocessing.get_context("fork").Pool(min(8, len(cases))) as pool:
        results = pool.map(trial, cases, chunksize=2)
    case = ValidationCase("pick", "program", tuple(range(len(cases))), program="package_tools.py",
                          require={"program_ok": True, "task_success": True})
    plan = ValidationPlan(1, "mochi", "deux-sim", (case,))
    output = "mixed" if mixed else "grid"
    summary = run_plan(plan, Path("run/aspire-mochi") / output, repo_root=".", run_command=write_outcome)
    print(summary["cases"][0]["passed_count"], "of", len(cases), "passed")
    assert summary["success"], [r for r in results if not (r["program_ok"] and r["task_success"])][:3]
