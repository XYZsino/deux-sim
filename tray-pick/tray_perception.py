"""Camera-only localization for the calibrated, horizontal DEUX packing station."""
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import trimesh

import layout

ROOT = Path(__file__).resolve().parent
MESH = {"bread": ROOT.parent/"assets/breadbag_model_v6/opaque_envelope.obj",
        "mochi": ROOT/"assets/chapssaltteok_update/blueberry_update.obj"}
FLOOR = layout.Z + layout.FLOOR


@lru_cache
def surface(kind):
    mesh = trimesh.load(MESH[kind], process=False)
    xyz, _ = trimesh.sample.sample_surface(mesh, 40000, seed=0)
    return cKDTree(xyz)


def fit_pose(kind, points):
    """Trimmed point-to-point ICP constrained to the tray plane and upright packages."""
    tree = surface(kind)
    points = points[::max(1, len(points)//1800)] - [0., 0., FLOOR]
    best = None
    for angle in (-100., -90., -80.):
        rotation = Rotation.from_euler("z", angle, degrees=True).as_matrix()
        offset = (points.min(0)+points.max(0))/2
        offset[2] = 0.
        for _ in range(25):
            dist, idx = tree.query((points-offset) @ rotation)
            keep = dist <= np.quantile(dist, .9)
            a, b = tree.data[idx[keep], :2], points[keep, :2]
            u, v = a-a.mean(0), b-b.mean(0)
            theta = np.arctan2(u[:, 0] @ v[:, 1]-u[:, 1] @ v[:, 0], (u*v).sum())
            new = Rotation.from_euler("z", theta).as_matrix()
            delta = b.mean(0) - new[:2, :2] @ a.mean(0) - offset[:2]
            change = np.linalg.norm(delta) + .05*np.linalg.norm(new-rotation)
            rotation = new
            offset[:2] += delta
            if change < 1e-5:
                break
        residual = tree.query((points-offset) @ rotation)[0]
        rmse = np.sqrt(np.mean(np.sort(residual)[:int(.9*len(residual))]**2))
        if best is None or rmse < best["rmse_m"]:
            best = dict(kind=kind, xyz=[*offset[:2], FLOOR], yaw_deg=np.degrees(theta),
                        rmse_m=float(rmse), coverage=float(np.mean(residual < .006)))
    return best


def unproject(row, col, z, k, transform):
    optical = np.column_stack(((col+.5-k[0, 2])*z/k[0, 0], (row+.5-k[1, 2])*z/k[1, 1], z))
    return optical @ transform[:3, :3].T + transform[:3, 3]


def localize(depth, K, world_camera, masks, kinds, scores):
    """Use aligned optical depth in metres. Never read simulation bodies or segmentation IDs."""
    depth = np.asarray(depth)
    if (depth.ndim != 2 or masks.shape != (len(kinds), *depth.shape) or scores.shape != (len(kinds),)
            or masks.dtype != bool or not set(kinds).issubset(MESH) or np.any((scores < 0) | (scores > 1))
            or K.shape != (3, 3) or world_camera.shape != (4, 4)
            or not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0
            or not np.allclose(world_camera[3], [0, 0, 0, 1])
            or not np.allclose(world_camera[:3, :3].T @ world_camera[:3, :3], np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(world_camera[:3, :3]), 1.)
            or not np.isfinite(world_camera).all() or not np.isfinite(scores).all()):
        raise ValueError("Invalid RGB-D observation or calibration")
    poses = []
    for i in np.argsort(-scores):
        kind = str(kinds[i])
        mask = ndimage.binary_erosion(masks[i], iterations=2)
        row, col = np.nonzero(mask & np.isfinite(depth) & (depth > 0))
        points = unproject(row, col, depth[row, col], K, world_camera)
        x, y, h = (points - [layout.X, layout.Y, FLOOR]).T
        points = points[(abs(x) < layout.DEPTH/2) & (abs(y) < layout.WIDTH/2) & (h > .005)]
        if len(points) < 80:
            continue
        height = np.quantile(points[:, 2], .98) - FLOOR
        if abs(height - (.174 if kind == "bread" else .040)) > .016:
            continue
        pose = fit_pose(kind, points)
        if (pose["rmse_m"] > .005 or pose["coverage"] < .80 or abs(pose["yaw_deg"]+90) > 18
                or any(np.linalg.norm(np.subtract(pose["xyz"], p["xyz"])) < .045 for p in poses)):
            continue
        poses.append(dict(pose, score=float(scores[i])))
    return poses


def surface_height(depth, camera, xyz, radius=.022):
    """Measure the height of the visible surface near a calibrated XY location."""
    k, transform = camera.intrinsics, camera.world_matrix
    row, col = np.mgrid[:depth.shape[0]:3, :depth.shape[1]:3]
    z = depth[row, col]
    valid = np.isfinite(z) & (z > 0)
    points = unproject(row[valid], col[valid], z[valid], k, transform)
    inside = np.linalg.norm(points[:, :2]-xyz[:2], axis=1) < radius
    if inside.sum() < 12:
        return None
    return float(np.quantile(points[inside, 2], .9) - FLOOR)


def recover_bags(depth, camera, poses, expected):
    """For missing bags only, fit tall connected surfaces from the same RGB-D frame."""
    if sum(p["kind"] == "bread" for p in poses) >= expected:
        return poses
    row, col = np.nonzero(np.isfinite(depth) & (depth > 0))
    points = unproject(row, col, depth[row, col], camera.intrinsics, camera.world_matrix)
    x, y, h = (points - [layout.X, layout.Y, FLOOR]).T
    tall = (abs(x) < layout.DEPTH/2) & (abs(y) < layout.WIDTH/2) & (h > .055) & (h < .20)
    mask = np.zeros(depth.shape, bool)
    mask[row[tall], col[tall]] = True
    labels, _ = ndimage.label(mask)
    recovered = list(poses)
    for label in np.flatnonzero(np.bincount(labels.ravel())[1:] >= 1000)+1:
        matches = localize(depth, camera.intrinsics, camera.world_matrix,
                           (labels == label)[None], np.array(["bread"]), np.array([0.]))
        for pose in matches:
            if all(np.linalg.norm(np.subtract(pose["xyz"], p["xyz"])) >= .045 for p in recovered):
                recovered.append(dict(pose, source="depth"))
    return recovered


def refresh_pick(depth, camera, name, source):
    """Re-fit one displaced package from the release frame, within its local neighborhood."""
    kind = name.split("_")[0]
    row, col = np.nonzero(np.isfinite(depth) & (depth > 0))
    relative = unproject(row, col, depth[row, col], camera.intrinsics, camera.world_matrix)-source
    radius = .11 if kind == "bread" else .065
    nearby = (relative[:, :2]**2).sum(axis=1) < radius**2
    mask = np.zeros(depth.shape, bool)
    mask[row[nearby], col[nearby]] = True
    poses = localize(depth, camera.intrinsics, camera.world_matrix, mask[None],
                     np.array([kind]), np.array([0.]))
    if len(poses) != 1:
        raise RuntimeError(f"Cannot re-localize {name}")
    shift = np.linalg.norm(np.subtract(poses[0]["xyz"], source))
    if not .003 < shift < .04:
        raise RuntimeError(f"Ambiguous displacement of {name}")
    return poses[0]
