"""Verify that three upright bread bags and three mochi settle in the open carrier."""
from dataclasses import replace
from pathlib import Path

import robosimstudio as rss
from scipy.spatial.transform import Rotation

from assets.handle_box import BOARD, DEPTH, HEIGHT, WIDTH, add_handle_box

root = Path(__file__).resolve().parent
physics = replace(rss.MUJOCO_500HZ, use_cuda_graph=False).with_backend(
    "*", rss.backend("mujoco", use_mujoco_cpu=True, enable_multiccd=True))
scene = rss.Scene(cell="void", name="Handle box capacity", physics=physics)
add_handle_box(scene, (0, 0, 0))
quat = tuple(Rotation.from_euler("z", -90, degrees=True).as_quat())
names = []
assets = (
    (root.parent/"assets/breadbag_model_v6", "opaque_envelope.obj"),
    (root/"assets/chapssaltteok_update", "blueberry_update.obj"),
)
for row, (folder, mesh) in enumerate(assets):
    for column, y in enumerate((-.145, 0., .145)):
        name = f"item_{row}_{column}"
        names.append(name)
        spec = rss.AssetSpec(path=str(folder/mesh),
                             collision_paths=tuple(map(str, sorted(folder.glob("collision_*.obj")))))
        scene.add(rss.body(name=name, asset=spec, at=((row-.5)*.127, y, .020),
                           quat=quat, mass=.08, friction=.8))

sim = scene.build()
try:
    solver = sim.pipeline.solver
    solver.update_data_interval = 0
    sim.run(100)
    model, data = solver.mj_model, solver.mj_data
    floor = next(i for i in range(model.ngeom) if model.geom(i).name.startswith("bakery_box_floor_"))
    supported = {
        model.body(model.geom_bodyid[c.geom[1] if c.geom[0] == floor else c.geom[0]]).name
        for c in data.contact if floor in c.geom and c.dist <= .001
    }
    assert set(names) <= supported, (supported, {name: data.body(name).xpos.tolist() for name in names})
    for name in names:
        body = data.body(name)
        x, y, z = body.xpos
        assert abs(x) < DEPTH/2-BOARD and abs(y) < WIDTH/2-BOARD
        assert abs(z-BOARD) < .005 and body.xmat[8] > .99, (name, body.xpos)
    assert HEIGHT > .174
    print("Three bread bags and three mochi stand on the open box floor.")
finally:
    sim.close()
