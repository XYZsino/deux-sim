"""cuRobo ESDF for observations not already represented by calibrated geometry."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

import layout
from tray_perception import FLOOR, unproject

CENTER = np.array([layout.X, layout.Y-.24, FLOOR+.30])
EXTENT = np.array([.96, 1.28, .64])
VOXEL = .01


def residual_depth(depth, camera, model, data):
    """Mask FK geometry for both arms, articulated fingers, fixtures and tracked stock."""
    k, transform = camera.intrinsics, camera.world_matrix
    if (depth.shape != (camera.height, camera.width) or k.shape != (3, 3)
            or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
            or transform.shape != (4, 4) or not np.isfinite(transform).all()
            or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(transform[:3, :3]), 1.)):
        raise ValueError("Invalid packing camera calibration or depth shape")
    row, col = np.nonzero(np.isfinite(depth) & (depth > .1) & (depth < 3.))
    points = unproject(row, col, depth[row, col], k, transform)
    inside = (abs(points-CENTER) < EXTENT/2).all(axis=1)
    if inside.sum() < 100:
        raise ValueError("Insufficient depth coverage of the packing station")
    # The support plane is already part of the calibrated station.
    inside &= points[:, 2] > FLOOR+.003
    points = points[inside]
    tree = cKDTree(points)
    keep = np.ones(len(points), bool)
    for i, body in enumerate(model.geom_bodyid):
        name = model.body(body).name
        if not (name.startswith(("deux_", "bread_", "mochi_"))
                or model.geom(i).name.startswith(("tray_", "bakery_box_"))):
            continue
        offset, half = model.geom_aabb[i].reshape(2, 3)
        rotation = data.geom_xmat[i].reshape(3, 3)
        center = data.geom_xpos[i] + rotation @ offset
        half = half + (.003 if not body else .006)
        ids = tree.query_ball_point(center, np.linalg.norm(half))
        if ids:
            local = (points[ids]-center) @ rotation
            keep[ids] &= (abs(local) > half).any(axis=1)
    out = np.zeros(depth.shape, np.float32)
    r, c = row[inside][keep], col[inside][keep]
    out[r, c] = depth[r, c]
    return out


def build_grid(depth, camera, model, data):
    """Build one 10 mm ESDF per plan in the cuRobo lift frame."""
    import torch
    from curobo.perception import FilterDepth, Mapper, MapperCfg
    from curobo.types import CameraObservation, Pose

    if depth.shape != (camera.height, camera.width):
        raise ValueError("Packing depth resolution does not match calibration")
    # One sample per 2x2 pixel block is still finer than a voxel at the tray.
    camera = camera.scaled(camera.width//2, camera.height//2)
    h, w = camera.height, camera.width
    raw = torch.tensor(depth[None, ::2, ::2], device="cuda", dtype=torch.float32)
    filtered, _ = FilterDepth((h, w), bilateral_kernel_size=3, bilateral_sigma_depth=.01)(raw)
    residual = residual_depth(filtered[0].cpu().numpy(), camera, model, data)
    lift = data.body("deux_lift")
    inverse = Rotation.from_quat(lift.xquat, scalar_first=True).inv()
    mapper = Mapper(MapperCfg(
        extent_meters_xyz=tuple(EXTENT), grid_center=inverse.apply(CENTER-lift.xpos),
        voxel_size=VOXEL, esdf_voxel_size=VOXEL, image_height=h, image_width=w,
    ))
    transform = camera.world_matrix
    rotation = inverse * Rotation.from_matrix(transform[:3, :3])
    observation = CameraObservation(
        depth_image=torch.as_tensor(residual[None], device="cuda"), depth_to_meter=1.,
        rgb_image=torch.zeros((1, h, w, 3), dtype=torch.uint8, device="cuda"),
        intrinsics=torch.tensor(camera.intrinsics[None], device="cuda", dtype=torch.float32),
        pose=Pose.from_list([*inverse.apply(transform[:3, 3]-lift.xpos),
                             *rotation.as_quat(scalar_first=True)]),
    )
    mapper.integrate(camera_observation=observation)
    grid = mapper.compute_esdf()
    if not torch.isfinite(grid.feature_tensor).all():
        raise RuntimeError("Invalid depth collision field")
    return grid, dict(residual_pixels=int(np.count_nonzero(residual)), voxel_m=VOXEL,
                      surface_voxels=int((grid.feature_tensor <= VOXEL).sum()))


def pick_changed(before, after, camera, source):
    """Compare a small patch above the next pickup using the existing release frame."""
    transform = camera.world_matrix
    point = np.asarray(source) + [0., 0., .04]
    pixel = camera.intrinsics @ (transform[:3, :3].T @ (point-transform[:3, 3]))
    x, y = np.floor(pixel[:2]/pixel[2]).astype(int)
    if x < 5 or y < 5 or x+5 >= before.shape[1] or y+5 >= before.shape[0]:
        return True
    area = np.s_[y-5:y+6, x-5:x+6]
    a, b = before[area], after[area]
    valid = np.isfinite(a) & np.isfinite(b) & (a > 0) & (b > 0)
    return bool(valid.sum() < 60 or np.median(abs(a[valid]-b[valid])) > .025)
