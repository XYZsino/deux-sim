"""Offline GPU regression for unmodelled obstacles, self masking and box fallback."""
from pathlib import Path
import sys

import mujoco as mj
import numpy as np
import torch
from curobo.scene import Scene, Cuboid
from curobo._src.geom.collision.buffer_collision import CollisionBuffer
from curobo._src.geom.collision.collision_scene import SceneCollisionCfg, create_scene_collision
from robosimstudio.core.cameras import CameraSpec

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tray-pick"))
from depth_mapping import CENTER, FLOOR, build_grid, pick_changed, residual_depth

x, y = CENTER[:2]
camera = CameraSpec(name="packing", eye=(x, y, FLOOR+1.), look_at=(x, y, FLOOR),
                    up=(0, 1, 0), width=256, height=256, fov_y=50)
model = mj.MjModel.from_xml_string(f"""
<mujoco><worldbody>
<body name="deux_lift" pos="{x} {y} {FLOOR}" euler="0 0 90">
  <geom type="box" size=".04 .04 .02" pos="0 0 .08"/>
</body>
</worldbody></mujoco>""")
data = mj.MjData(model)
mj.mj_fwdPosition(model, data)
depth = np.ones((256, 256), np.float32)
depth[120:136, 120:136] = .9
assert not residual_depth(depth, camera, model, data).any()
try:
    residual_depth(depth*0, camera, model, data)
except ValueError:
    pass
else:
    raise AssertionError("Missing depth cannot establish a clear work area")
changed = depth.copy()
changed[113:143, 172:204] = .8
point = [x+.19, y, FLOOR]
assert not pick_changed(depth, depth, camera, point)
assert pick_changed(depth, changed, camera, point)
grid, stats = build_grid(changed, camera, model, data)
assert stats["surface_voxels"] > 0
cfg = SceneCollisionCfg(scene_model=Scene(), cache={"obb": 1, "voxel": dict(dims=grid.dims, voxel_size=grid.voxel_size)})
checker = create_scene_collision(cfg)
# The rotated lift maps the obstacle at world +X to local -Y.
q = torch.tensor([[[[0., -.175, .2, .022], [0., 0., .1, .022], [0., .2, .2, .022]]]], device="cuda")
box = Cuboid(name="wall", dims=[.1, .003, .1], pose=[0., .2, .2, 1., 0., 0., 0.])
for boxes in ([box], []):
    checker.load_collision_model(Scene(cuboid=boxes, voxel=[grid]))
    costs = checker.get_sphere_distance_raw(
        q, CollisionBuffer.from_shape(q.shape, cfg.device_cfg),
        cfg.device_cfg.to_device([1.]), cfg.device_cfg.to_device([0.])).flatten()
    assert (costs > 0).tolist() == [True, False, bool(boxes)], costs
print("Depth-only obstacle detected with and without boxes", stats)
