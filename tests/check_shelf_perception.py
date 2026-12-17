"""Recover calibrated object centers and reject occluded or off-shelf masks."""
import numpy as np

from shelf_perception import _center


def check():
    shelf_z = 1.11
    expected = np.array([5.7, -9.7])
    angle = np.linspace(0, 2*np.pi, 60, endpoint=False)
    rim = expected + .026*np.column_stack((np.cos(angle), np.sin(angle)))
    can = np.column_stack((rim, np.full(len(rim), shelf_z+.122)))
    assert np.allclose(_center(can, "cola", shelf_z), [*expected, shelf_z])
    assert _center(can[:20], "cola", shelf_z) is None
    assert _center(can - [0, 0, .25], "cola", shelf_z) is None

    x, y = np.meshgrid(np.linspace(-.045, .045, 15), np.linspace(-.09, .09, 30))
    theta = .17
    rot = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
    planar = np.column_stack((x.ravel(), y.ravel()))
    box = np.column_stack((planar@rot.T + expected, np.full(x.size, shelf_z+.02425)))
    assert np.allclose(_center(box, "gopizza", shelf_z), [*expected, shelf_z])
    assert _center(box[planar[:, 0] < .015], "gopizza", shelf_z) is None


def check_rgbd_and_tracking():
    from types import SimpleNamespace
    from shelf_perception import Detection, ShelfTracker, detect_frame

    h, w, focal = 240, 360, 900.
    cam = SimpleNamespace(name="shelf_overhead", near=.01,
                          intrinsics=np.array([[focal, 0, w/2], [0, focal, h/2], [0, 0, 1]]),
                          world_matrix=np.diag([1., -1., -1., 1.]))
    cam.world_matrix[2, 3] = 1.
    row, col = np.indices((h, w))
    u, v = (col-w/2)/focal, (h/2-row)/focal
    depth = np.ones((h, w))
    rgb = np.full((h, w, 3), 100, dtype=np.uint8)

    box_xy = np.array([-.08, 0])
    box = (abs(u*(1-.02425)-box_xy[0]) < .045) & (abs(v*(1-.02425)-box_xy[1]) < .09)
    depth[box] = 1-.02425
    rgb[box] = [160, 76, 25]

    can_xy = np.array([.07, .005])
    radius = np.hypot(u*(1-.122)-can_xy[0], v*(1-.122)-can_xy[1])
    can = radius < .033
    depth[can] = 1-.119
    rgb[can] = [172, 18, 28]
    lid = radius < .028
    rgb[lid] = [140, 140, 140]
    rim = abs(radius - .026) < .0007
    depth[rim] = 1-.122

    items = detect_frame(rgb, depth, cam, 0.)
    assert {d.kind for d in items} == {"gopizza", "cola"}
    for item in items:
        expected, pixels = (box_xy, box) if item.kind == "gopizza" else (can_xy, can)
        assert np.linalg.norm(item.xyz[:2] - expected) < .002
        assert np.array_equal(item.masks[cam.name], pixels)
    assert not detect_frame(np.full_like(rgb, 100), depth, cam, 0.)
    assert not detect_frame(rgb, np.ones_like(depth), cam, 0.)

    bag = (abs(u*(1-.17376)) < .0505) & (abs(v*(1-.17376)) < .064)
    bags = detect_frame(rgb, np.where(bag, 1-.17376, 1.), cam, 0.)
    assert len(bags) == 1 and bags[0].kind == "breadbag"
    assert np.linalg.norm(bags[0].xyz) < .002
    assert not detect_frame(rgb, np.where(bag & (u < 0), 1-.17376, 1.), cam, 0.)

    other = Detection("cola", np.array([.08, -.2, 0]), {"shelf_overhead": can.copy()})
    tracker = ShelfTracker()
    first = tracker.update(items + [other], [])
    assert set(first) == {"cola", "cola_2", "gopizza"}
    assert np.array_equal(first["cola"], other.xyz)
    seen_later = Detection("cola", other.xyz+[0, .015, 0], {"shelf_oblique": can.copy()})
    second = tracker.update(items[::-1], [seen_later])
    assert set(second) == set(first) and np.array_equal(second["cola"], seen_later.xyz)
    assert "cola" not in tracker.masks["shelf_overhead"] and "cola" in tracker.masks["shelf_oblique"]
    assert not tracker.update([], [])
    third = tracker.update([], [seen_later])
    assert set(third) == {"cola"}
    tracker.retire("cola")
    assert not tracker.masks["shelf_oblique"]
    assert set(tracker.update(items + [other], [])) == {"cola_2", "cola_3", "gopizza"}


def check_display_pickup_limits():
    from primitive_pick import pickup_actions

    context = dict(origin=np.array([5.06, -10.055, .09]), height=1.02, shelf_center_y=-9.60,
                   hand_contacts=lambda sim: {"left": [], "right": []})
    for kind, y in (("gopizza", -8.70), ("gopizza", -8.92), ("cola", -10.56)):
        pickup_actions(None, None, "left", kind, context, kind=kind, position=[5.54, y, 1.11])
    try:
        pickup_actions(None, None, "left", "gopizza", context, kind="gopizza", position=[5.54, -8.4, 1.11])
    except RuntimeError as exc:
        assert "outside the pickup shelf" in str(exc)
    else:
        raise AssertionError("Accepted a target beyond the shelf")


if __name__ == "__main__":
    check()
    check_rgbd_and_tracking()
    check_display_pickup_limits()
    print("RGB-D detection, pixel masks, temporal IDs and occlusion checks passed.")
