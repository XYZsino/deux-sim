"""Keep the original wrapper between the two knots and close the ends."""
from collections import Counter
from pathlib import Path
from shutil import copyfile

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
ORIGINAL = ROOT.parent / "assets/chapssaltteok"
UPDATED = ROOT / "run/mochi_review"
RING = 72
FIRST, LAST = 17 * RING + 1, 90 * RING


def trim(path, destination):
    lines = path.read_text().splitlines()
    vertices = [list(map(float, line.split()[1:])) for line in lines if line.startswith("v ")]
    uv = [line[3:] for line in lines if line.startswith("vt ")]
    faces = [tuple(tuple(map(int, token.split("/"))) for token in line.split()[1:])
             for line in lines if line.startswith("f ")]
    body_faces = [face for face in faces if all(FIRST <= v <= LAST for v, _ in face)]
    body = vertices[FIRST - 1:LAST]
    faces = [tuple((v - FIRST + 1, t) for v, t in face) for face in body_faces]
    edges = [(a, b) for face in faces for a, b in zip(face, face[1:] + face[:1])]
    counts = Counter(tuple(sorted((a[0], b[0]))) for a, b in edges)

    for direction in (-1, 1):
        start = 1 if direction < 0 else LAST - FIRST - RING + 2
        ring = range(start, start + RING)
        seam = [(b, a) for a, b in edges if a[0] in ring and counts[tuple(sorted((a[0], b[0])))] == 1]
        assert len(seam) == RING
        seam_uv = {v: t for (v, t), _ in seam}
        points = np.array([body[i - 1] for i in ring])
        center = points.mean(axis=0)
        uv_center = np.mean([list(map(float, uv[t - 1].split())) for t in seam_uv.values()], axis=0)
        previous = {i: (i, seam_uv[i]) for i in ring}
        for angle in np.linspace(0, np.pi / 2, 6)[1:-1]:
            current = {}
            for i, point in zip(ring, points):
                p = center + np.cos(angle) * (point - center)
                p[0] += direction * .0009 * np.sin(angle)
                body.append(p.tolist())
                t = np.array(list(map(float, uv[seam_uv[i] - 1].split())))
                uv.append(" ".join(map(str, uv_center + np.cos(angle) * (t - uv_center))))
                current[i] = (len(body), len(uv))
            for (a, _), (b, _) in seam:
                faces.extend(((previous[a], previous[b], current[a]),
                              (previous[b], current[b], current[a])))
            previous = current
        center[0] += direction * .0009
        body.append(center.tolist())
        uv.append(" ".join(map(str, uv_center)))
        faces.extend((previous[a], previous[b], (len(body), len(uv))) for (a, _), (b, _) in seam)

    mesh = trimesh.Trimesh(vertices=body, faces=[[v-1 for v, _ in face] for face in faces], process=False)
    assert mesh.is_watertight and mesh.is_winding_consistent
    assert np.array_equal(body[:LAST-FIRST+1], vertices[FIRST-1:LAST])
    used = sorted({t for face in faces for _, t in face})
    remap = {t: i for i, t in enumerate(used, 1)}
    output = ["mtllib wrapper.mtl", f"o mochi_{path.stem}_update", "usemtl wrapper"]
    output.extend("v " + " ".join(f"{x:.7f}" for x in p) for p in body)
    output.extend("vt " + uv[t-1] for t in used)
    output.extend("f " + " ".join(f"{v}/{remap[t]}" for v, t in face) for face in faces)
    (destination / f"{path.stem}_update.obj").write_text("\n".join(output) + "\n")


def generate(destination):
    destination.mkdir(parents=True, exist_ok=True)
    for path in sorted(ORIGINAL.glob("*.obj")):
        if not path.name.startswith("collision_"):
            trim(path, destination)
    for name in ("wrapper.mtl", "wrappers.png"):
        copyfile(ORIGINAL / name, destination / name)


if __name__ == "__main__":
    generate(UPDATED)
