"""Generate the slotted paper handle and side wings."""
from pathlib import Path

from shapely.geometry import LineString, Polygon
from shapely.geometry.polygon import orient
from shapely.ops import triangulate

OUT = Path(__file__).with_name("handle_box_meshes")


def write_panel(name, profile):
    profile = orient(profile, sign=1.)
    triangles = [triangle for triangle in triangulate(profile) if profile.covers(triangle)]
    assert abs(sum(t.area for t in triangles) - profile.area) < 1e-9
    vertices = {}
    faces = []

    def vertex(x, y, z):
        xyz = x, round(y, 8), round(z, 8)
        if xyz not in vertices:
            vertices[xyz] = len(vertices) + 1
        return vertices[xyz]

    wall = .0015
    for triangle in triangles:
        points = list(triangle.exterior.coords)[:-1]
        if not triangle.exterior.is_ccw:
            points.reverse()
        for x in (-wall, wall):
            face = [vertex(x, *point) for point in points]
            faces.append(face if x > 0 else face[::-1])
    for ring in (profile.exterior, *profile.interiors):
        points = list(ring.coords)
        for a, b in zip(points, points[1:]):
            faces.append([vertex(-wall, *b), vertex(wall, *b), vertex(wall, *a), vertex(-wall, *a)])

    OUT.mkdir(exist_ok=True)
    lines = ["# Folded cardstock, metres"]
    lines += [f"v {x:.8f} {y:.8f} {z:.8f}" for x, y, z in vertices]
    lines += ["f " + " ".join(map(str, face)) for face in faces]
    (OUT/f"{name}.obj").write_text("\n".join(lines)+"\n")


def main():
    # Wide grip panel with a rounded cutout and rounded paper corners.
    handle = Polygon([(-.205, 0.), (.205, 0.), (.201, .060), (.188, .073),
                      (-.188, .073), (-.201, .060)]).buffer(-.006).buffer(.006)
    grip = LineString([(-.076, .037), (.076, .037)]).buffer(.014, quad_segs=8)
    write_panel("handle", handle.difference(grip))
    write_panel("side_wing", Polygon([(-.136, 0.), (.136, 0.), (.101, .060), (-.101, .060)]))


if __name__ == "__main__":
    main()
