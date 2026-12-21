"""Open folded-paper bakery box with separate walls and a physical interior."""
from pathlib import Path

import numpy as np
import robosimstudio as rss
from scipy.spatial.transform import Rotation

DEPTH, WIDTH, HEIGHT = .28, .44, .09
BOARD = .003
YELLOW = (.99, .77, .38)
LINER = (.92, .83, .66)


def add_bakery_box(scene, origin):
    depth, width, wall = DEPTH / 2, WIDTH / 2, BOARD / 2

    def panel(name, center, half, color=LINER, *, rotation=None, collide=True):
        pos = tuple(np.asarray(origin) + center)
        at = pos if rotation is None else (*pos, *rotation.as_quat())
        scene.add(rss.slab(name=f"bakery_box_{name}", at=at, half=half, color=color,
                           collide=collide, friction=.65))

    panel("floor", (0, 0, wall), (depth, width, wall), LINER)
    skin = .00025
    panel("underside", (0, 0, -skin), (depth, width, skin), YELLOW, collide=False)
    z = BOARD + HEIGHT / 2
    for sign, name in ((-1, "right"), (1, "left")):
        panel(name, (0, sign * (width-wall), z), (depth-BOARD, wall, HEIGHT/2))
        panel(f"{name}_outside", (0, sign * (width+skin), z), (depth, skin, HEIGHT/2),
              YELLOW, collide=False)
    panel("front", (-depth+wall, 0, z), (wall, width, HEIGHT/2))
    panel("back", (depth-wall, 0, z), (wall, width, HEIGHT/2))

    hinge = np.array((depth-wall, 0, BOARD+HEIGHT))
    rotation = Rotation.from_euler("y", 20, degrees=True)
    panel("lid", hinge + rotation.apply((0, 0, depth)), (wall, width, depth), rotation=rotation)
    for sign, name in ((-1, "front"), (1, "back")):
        panel(f"{name}_outside", (sign * (depth+skin), 0, z), (skin, width, HEIGHT/2),
              YELLOW, collide=False)
    panel("lid_outside", hinge + rotation.apply((wall+skin, 0, depth)),
          (skin, width, depth), YELLOW, rotation=rotation, collide=False)

    def lid_at(offset):
        return hinge + rotation.apply(offset)

    def detail(name, mesh_name, center, color, orientation=None):
        pos = tuple(np.asarray(origin) + center)
        quat = (0, 0, 0, 1) if orientation is None else tuple(orientation.as_quat())
        mesh = Path(__file__).with_name("bakery_box_meshes") / f"{mesh_name}.obj"
        scene.add(rss.StaticSpec(name=f"bakery_box_{name}", xform=(*pos, *quat), color=color,
                                 asset=rss.AssetSpec(path=str(mesh), skip_mesh_approximation=True),
                                 collide=False))

    crease = (.68, .56, .37)
    edge = (.79, .68, .49)
    panel("hinge_score", lid_at((-.0018, 0, .003)), (.00023, width-.004, .001),
          crease, rotation=rotation, collide=False)
    panel("tuck_score", lid_at((-.0018, 0, DEPTH-.001)), (.00023, width-.005, .0008),
          crease, rotation=rotation, collide=False)

    flap_angle = rotation * Rotation.from_euler("y", -27, degrees=True)
    flap = lid_at((0, 0, DEPTH))
    tab = flap + flap_angle.apply((0, 0, .034))
    for name, mesh, pos in (("tuck_flap", "tuck_flap", flap), ("locking_tab", "locking_tab", tab)):
        detail(name, mesh, pos, LINER, flap_angle)
        detail(name+"_outside", mesh, pos + flap_angle.apply((.00036, 0, 0)), YELLOW, flap_angle)

    for sign, side in ((-1, "right"), (1, "left")):
        wing_angle = rotation * Rotation.from_euler("z", 90 - sign * 20, degrees=True)
        wing = lid_at((0, sign * (width-.001), 0))
        detail(f"{side}_dust_flap", "dust_flap", wing, LINER, wing_angle)
        detail(f"{side}_dust_flap_outside", "dust_flap",
               wing + wing_angle.apply((sign * .00036, 0, 0)), YELLOW, wing_angle)
        panel(f"{side}_rim_edge", (0, sign*(width-wall), BOARD+HEIGHT+.00025),
              (depth-BOARD, wall, .00025), edge, collide=False)

    panel("front_rim_edge", (-depth+wall, 0, BOARD+HEIGHT+.00025),
          (wall, width, .00025), edge, collide=False)
    panel("back_rim_edge", (depth-wall, 0, BOARD+HEIGHT+.00025),
          (wall, width, .00025), edge, collide=False)
    panel("tuck_slot", (-depth-2*skin-.00015, 0, BOARD+HEIGHT-.010),
          (.00015, .042, .0013), crease, collide=False)
    detail("lounge_x", "lounge_x", (-depth-2*skin-.00032, 0, .044), (.29, .12, .105))
