"""Estimated recording cameras and explicit reference rectification.

The live ego view is pinhole/rectified. It must be compared to a rectified
reference, not directly to the raw fisheye recording. The original videos stay
unchanged. Image-edge distortion remains unvalidated.
"""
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
    # 90 px is deliberately chosen as the output pinhole focal length. This is
    # NOT the raw radial projection; rectify_right_grasp_reference supplies
    # the matching reference domain, cropping the widest recorded rays.
    return rss.replace(camera,xform=tuple(fit['xform']),fx=90.,fy=90.,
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
    return rss.replace(camera,xform=tuple(fit['xform']),fx=90.,fy=90.,
                       cx=fit['cx'],cy=fit['cy'],near=.005)


