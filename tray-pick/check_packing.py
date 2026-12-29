"""Exercise the live routine and verify both box support and a stationary lift command."""
import ast
from pathlib import Path
import subprocess

from robosimstudio_real2sim_agent.wire import request

root = Path(__file__).resolve().parent
sock = root / "run/ctl.sock"


def evaluate(code):
    result = request(sock, {"cmd": "eval", "code": code}, timeout=5)
    assert result["ok"], result
    return ast.literal_eval(result["value"]) if result["value"] is not None else None


subprocess.run([root / "ctl", "reset"], check=True)
evaluate("""
lift_trace = []
def track_lift(sim):
    solver = sim.pipeline.solver
    joint = solver.mj_model.joint("deux_lift_joint")
    index = sim.model.joint_qd_start.numpy()[sim.model.joint_label.index("deux/lift_joint")]
    lift_trace.append((float(sim.pipeline.control.joint_target_q.numpy()[index]),
                       float(solver.mj_data.qpos[joint.qposadr[0]])))
sim.last_post_step_hooks.append(track_lift)
""")
try:
    subprocess.run([root / "ctl", "play", "오른손으로 빵·떡 담기", "--wait", "--wait-limit", "360"], check=True)
    result = evaluate('live.last_script["result"]')
    assert result["success"] and result["frames"] > 0 and result["separated"], result
    expected, packed, touching, target_range, measured_range, min_gap = evaluate("""
def packing_result():
    solver = sim.pipeline.solver
    model, data = solver.mj_model, solver.mj_data
    floor = next(i for i in range(model.ngeom) if model.geom(i).name.startswith("bakery_box_floor_"))
    supported = {
        model.body(model.geom_bodyid[c.geom[1] if c.geom[0] == floor else c.geom[0]]).name
        for c in data.contact if floor in c.geom and c.dist <= .001
    }
    from packing import settled_gaps
    command, actual = map(list, zip(*lift_trace))
    gap = min(g for _, _, g in settled_gaps(model, data, positions))
    return (sorted(positions), sorted(supported & positions.keys()), hand_contacts(sim),
            max(command)-min(command), max(actual)-min(actual), gap)
packing_result()
""")
finally:
    evaluate('sim.last_post_step_hooks.remove(track_lift) if "track_lift" in globals() and track_lift in sim.last_post_step_hooks else None')
assert expected == packed and touching == {"left": [], "right": []}, (expected, packed, touching)
from packing import MIN_SETTLED_GAP

assert target_range < 1e-6, target_range
assert min_gap >= MIN_SETTLED_GAP, min_gap
print(f"All {len(packed)} items settled on the box floor with at least {min_gap*1000:.1f} mm between them. Lift command unchanged, measured span {measured_range*1000:.2f} mm.")
