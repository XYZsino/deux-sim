"""Deep folded paper carrier in its open loading or closed carrying configuration."""
from pathlib import Path

import numpy as np
import robosimstudio as rss
from scipy.spatial.transform import Rotation

from .bakery_box import BOARD, DEPTH, WIDTH

HEIGHT = .197
RISE = .037
IVORY = (.985, .965, .904)
LINER = (.962, .937, .865)
EDGE = (.88, .85, .76)
MARK = (.075, .14, .24)
ASSETS = Path(__file__).resolve().parent


def add_handle_box(scene, origin, *, closed=False):
    origin = np.asarray(origin)
    depth, width, wall = DEPTH/2, WIDTH/2, BOARD/2
    top = HEIGHT + BOARD

    def slab(name, center, half, color=LINER, rotation=None, *, collide=True):
        pos = tuple(origin + center)
        at = pos if rotation is None else (*pos, *rotation.as_quat())
        scene.add(rss.slab(name=f"bakery_box_{name}", at=at, half=half, color=color,
                           friction=.65, collide=collide))

    def detail(name, file, center, color, rotation=None, *, scale=1.):
        rotation = Rotation.identity() if rotation is None else rotation
        scene.add(rss.StaticSpec(name=f"bakery_box_{name}",
                                 xform=(*(origin + center), *rotation.as_quat()), color=color,
                                 asset=rss.AssetSpec(path=str(file), scale=scale, skip_mesh_approximation=True),
                                 collide=False))

    slab("floor", (0, 0, wall), (depth, width, wall))
    for sign, side in ((-1, "right"), (1, "left")):
        slab(side, (0, sign*(width-wall), BOARD+HEIGHT/2), (depth-BOARD, wall, HEIGHT/2))
        slab(side+"_outside", (0, sign*(width+.00024), BOARD+HEIGHT/2),
             (depth, .00024, HEIGHT/2), IVORY, collide=False)
        slab(side+"_edge", (0, sign*(width-wall), top+.0003), (depth-BOARD, wall, .0003),
             EDGE, collide=False)
    for sign, side in ((-1, "front"), (1, "rear")):
        slab(side, (sign*(depth-wall), 0, BOARD+HEIGHT/2), (wall, width, HEIGHT/2))
        slab(side+"_outside", (sign*(depth+.00024), 0, BOARD+HEIGHT/2),
             (.00024, width, HEIGHT/2), IVORY, collide=False)
        slab(side+"_edge", (sign*(depth-wall), 0, top+.0003), (wall, width, .0003),
             EDGE, collide=False)
    logo = ASSETS/"bakery_box_meshes/lounge_x.obj"
    detail("logo", logo, (-depth-.0009, 0, .102), MARK, scale=1.18)

    # Each main flap folds to the center ridge. Its end continues as a flat grip tab.
    handle_path = ASSETS/"handle_box_meshes/handle.obj"
    for sign, side in ((-1, "near"), (1, "far")):
        if closed:
            tip = np.array([sign*wall, 0, top+RISE])
        else:
            # The two handle leaves unfold outward to expose the full mouth.
            tip = np.array([sign*(depth+.058), 0, top-.122])
        hinge = np.array([sign*(depth-wall), 0, top])
        vector = tip-hinge
        rotation = Rotation.from_euler("y", -np.arctan2(vector[2], vector[0]))
        outward_sign = -sign if closed else sign
        outside = rotation.apply([0, 0, outward_sign*.00185])
        slab(f"{side}_roof", (hinge+tip)/2, (np.linalg.norm(vector)/2, width-BOARD, wall),
             rotation=rotation)
        slab(f"{side}_paper", (hinge+tip)/2+outside,
             (np.linalg.norm(vector)/2, width-BOARD, .00035), IVORY, rotation, collide=False)
        slab(f"{side}_score", hinge + vector*.014,
             (.0011, width-BOARD, .00165), EDGE, rotation, collide=False)

        handle_rotation = Rotation.from_euler("y", np.arctan2(vector[0], vector[2])) if not closed else None
        detail(f"{side}_handle", handle_path, tip, IVORY, handle_rotation)

    wing_path = ASSETS/"handle_box_meshes/side_wing.obj"
    for sign in (-1, 1):
        side = np.array([0., sign*(width-wall), top])
        facing = Rotation.from_euler("z", -90, degrees=True)
        tilt = 0 if closed else -sign*90
        detail(f"side_wing_{sign}", wing_path, side, IVORY,
               Rotation.from_euler("x", tilt, degrees=True) * facing)
