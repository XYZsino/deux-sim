"""Build the folded carton profiles and trace the logo from the wrapper atlas."""
from pathlib import Path

import numpy as np
from PIL import Image
import trimesh

ASSETS = Path(__file__).resolve().parent / "assets"
OUT = ASSETS / "bakery_box_meshes"


def profile(name, points):
    vertices = [(x, y, z) for x in (-.0015, .0015) for y, z in points]
    trimesh.convex.convex_hull(vertices).export(OUT / f"{name}.obj")


if __name__ == "__main__":
    profile("tuck_flap", [(-.205, 0), (.205, 0), (.188, .025), (.166, .035),
                         (-.166, .035), (-.188, .025)])
    profile("locking_tab", [(-.051, 0), (.051, 0), (.044, .010), (.036, .017),
                           (-.036, .017), (-.044, .010)])
    profile("dust_flap", [(0, .019), (.020, .052), (.048, .091), (.048, .239),
                          (.026, .270), (0, .277)])

    atlas = Image.open(ASSETS / "chapssaltteok_update/wrappers.png").convert("RGB")
    logo = atlas.crop((143, 317, 170, 433)).transpose(Image.Transpose.ROTATE_270)
    mask = np.min(np.asarray(logo), axis=2) > 185
    rows, columns = np.where(mask)
    mask = mask[rows.min():rows.max()+1, columns.min():columns.max()+1]
    height, width = mask.shape
    scale = .136 / width
    vertices = []
    faces = []
    for row, pixels in enumerate(mask):
        transitions = np.flatnonzero(np.diff(np.r_[False, pixels, False]))
        for left, right in zip(transitions[::2], transitions[1::2]):
            a, b = (width/2-right)*scale, (width/2-left)*scale
            top, bottom = (height/2-row)*scale, (height/2-row-1)*scale
            i = len(vertices)
            vertices.extend([(0, a, bottom), (0, a, top), (0, b, top), (0, b, bottom)])
            faces.extend([(i, i+1, i+2), (i, i+2, i+3)])
    assert 4 < width / height < 8 and faces
    trimesh.Trimesh(vertices=vertices, faces=faces, process=False).export(OUT / "lounge_x.obj")
