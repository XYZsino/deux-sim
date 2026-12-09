"""Cooperative stop at a tool-defined contact-safe checkpoint."""
import numpy as np


class ToolStopped(Exception):
    pass


def settle(sim, contacts, side=None, target=None):
    # Keep all position targets, including the fingers, fixed while the PD drives brake.
    solver = sim.pipeline.solver
    model, data = solver.mj_model, solver.mj_data
    axes = [model.joint("deux_"+name).dofadr[0] for name in
            ("cafe_base_x", "cafe_base_y", "cafe_base_yaw", "lift_joint")]
    stable = 0
    for _ in range(3 * int(sim.pipeline.control_hz)):
        yield
        touching = contacts(sim)
        if side and touching[side] != [target]:
            raise RuntimeError("Grasp changed while stopping.")
        if not side and any(touching.values()):
            raise RuntimeError("Unexpected contact while stopping.")
        stable = stable + 1 if np.max(np.abs(data.qvel[axes])) < .01 else 0
        if stable >= 5:
            raise ToolStopped()
    raise RuntimeError("Base or lift did not settle before handoff.")
