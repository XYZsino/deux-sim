"""Wrist mounting estimates, pinhole render intrinsics and raw fisheye output."""
from functools import lru_cache
from pathlib import Path
import json
import numpy as np

ROOT=Path(__file__).resolve().parent


def right_grasp_estimate():
    """Working radial-ray fit, independently checked on episode 9 thumb tracks."""
    return json.loads((ROOT/'ref/right_grasp_radial_working.json').read_text())


def right_grasp_rectified_spec(camera):
    """Pinhole view of the fitted rays; pair only with rectified references."""
    import robosimstudio as rss
    fit=right_grasp_estimate()
    return rss.replace(camera,xform=tuple(fit['xform']),fx=fit['rectified_output']['fx'],fy=fit['rectified_output']['fy'],
                       cx=fit['cx'],cy=fit['cy'])


def left_grasp_estimate():
    """Fixed-origin equidistant estimate; episode-9 thumb check only."""
    return json.loads((ROOT/'ref/left_grasp_equidistant_working.json').read_text())


def left_grasp_rectified_spec(camera):
    """Render fitted left-wrist rays in an explicitly rectified pinhole view."""
    # Source sensor origin sits behind a CAD face ~1 mm along the optical axis.
    # Clip that near sensor-cover surface; ray pose and physical geometry stay unchanged.
    import robosimstudio as rss
    fit=left_grasp_estimate()
    return rss.replace(camera,xform=tuple(fit['xform']),fx=fit['rectified_output']['fx'],fy=fit['rectified_output']['fy'],
                       cx=fit['cx'],cy=fit['cy'],near=.005)


@lru_cache(maxsize=1)
def wrist_lens():
    """Both M27210H08 lenses use the right-hand reference fit at 640x480."""
    fit = right_grasp_estimate()
    theta = np.deg2rad(80.)
    k1 = fit["k1"]
    focal = fit["f"]
    # Preserve the fitted linear and cubic terms. Constrain the outer rays with the fifth-order term.
    k2 = (np.hypot(320., 240.) / (focal * theta) - 1 - k1 * theta**2) / theta**4
    return focal, k1, k2


@lru_cache(maxsize=8)
def _wrist_map(width, height, fx, fy, cx, cy, scale_x=1., scale_y=1.):
    focal, k1, k2 = wrist_lens()
    y, x = np.indices((height, width), dtype=float)
    dx = (x + .5 - cx) * 640 / width
    dy = (y + .5 - cy) * 480 / height
    radius = np.hypot(dx, dy)
    distorted = radius / focal
    theta = np.minimum(distorted, np.deg2rad(80.))
    for _ in range(6):
        residual = theta * (1 + k1 * theta**2 + k2 * theta**4) - distorted
        theta -= residual / (1 + 3 * k1 * theta**2 + 5 * k2 * theta**4)
    scale = np.divide(np.tan(theta), radius, out=np.full_like(radius, 1 / focal), where=radius > 0)
    return np.asarray([(cy + fy * dy * scale) * scale_y - .5,
                       (cx + fx * dx * scale) * scale_x - .5], dtype=np.float32)


def rgb_render_spec(cam):
    # The fisheye magnifies central pinhole samples by up to 3x.
    if cam.name in ("left_wrist_rgb", "right_wrist_rgb"):
        return cam.scaled(cam.width * 3, cam.height * 3)
    return cam


def sensor_rgb(cam, pixels):
    """Sample the pinhole render along the rays of the physical wrist lens."""
    if cam.name not in ("left_wrist_rgb", "right_wrist_rgb"):
        return pixels
    from scipy.ndimage import map_coordinates
    k = cam.intrinsics
    coords = _wrist_map(cam.width, cam.height, k[0, 0], k[1, 1], k[0, 2], k[1, 2],
                        pixels.shape[1] / cam.width, pixels.shape[0] / cam.height)
    return np.stack([map_coordinates(channel, coords, order=1, mode="nearest")
                     for channel in pixels.transpose(2, 0, 1)], axis=-1)
