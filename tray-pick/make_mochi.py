"""Apply the approved wrapper meshes with a 6% stretch along the long axis."""
from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory

from trim_tails import ORIGINAL, generate

import trimesh

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "assets/chapssaltteok_update"
STRETCH = 1.06


def install_meshes(source):
    for path in sorted(source.glob("*_update.obj")):
        lines = []
        for line in path.read_text().splitlines():
            if line.startswith("v "):
                _, x, y, z = line.split()
                line = f"v {float(x) * STRETCH:.7f} {y} {z}"
            lines.append(line)
        (OUT / path.name).write_text("\n".join(lines) + "\n")

    for name in ("wrapper.mtl", "wrappers.png"):
        copyfile(source / name, OUT / name)

    # The original center collider preserves the wrapper profile without the tails.
    collider = trimesh.load_mesh(ORIGINAL / "collision_0.obj", process=False)
    collider.apply_scale((STRETCH, 1, 1))
    assert collider.is_volume
    collider.export(OUT / "collision_0.obj")



if __name__ == "__main__":
    with TemporaryDirectory() as temp:
        source = Path(temp)
        generate(source)
        install_meshes(source)
