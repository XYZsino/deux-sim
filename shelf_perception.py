"""Segment RGB-D shelf images, fit item geometry and associate detections over time."""
from dataclasses import dataclass, field
import numpy as np
from scipy import ndimage
from scipy.optimize import linear_sum_assignment
from scipy.spatial import ConvexHull, QhullError


HEIGHTS = {"cola": .122, "gopizza": .02425, "breadbag": .17376}


def _center(points, kind, shelf_z):
    if len(points) < 20:
        return None
    height = HEIGHTS[kind]
    top = np.max(points[:, 2])
    bottom = top - height
    if abs(bottom - shelf_z) > .004:
        return None

    if kind == "cola":
        # The 355 ml can has a raised circular rim. Side pixels bias off-axis centroids.
        rim = points[points[:, 2] >= top - .0005, :2]
        if len(rim) < 10:
            return None
        origin = rim.mean(axis=0)
        offsets = rim - origin
        design = np.column_stack((2*offsets, np.ones(len(rim))))
        fit, _, rank, _ = np.linalg.lstsq(design, np.sum(offsets**2, axis=1), rcond=None)
        xy = origin + fit[:2]
        radial = rim - xy
        radii = np.linalg.norm(radial, axis=1)
        angles = np.sort(np.arctan2(radial[:, 1], radial[:, 0]))
        gaps = np.diff(np.r_[angles, angles[0] + 2*np.pi])
        if rank != 3 or gaps.max() > 2.5 or np.quantile(abs(radii - .026), .9) > .002:
            return None
    else:
        xy_points = points[:, :2]
        try:
            hull = ConvexHull(xy_points)
        except QhullError:
            return None
        # Reject a partially hidden item before centering its oriented footprint.
        footprint = (.101, .128) if kind == "breadbag" else (.09, .18)
        if hull.volume < .80 * np.prod(footprint):
            return None
        edges = xy_points[hull.vertices]
        vectors = np.roll(edges, -1, axis=0) - edges
        axes = vectors / np.linalg.norm(vectors, axis=1)[:, None]
        across = np.column_stack((-axes[:, 1], axes[:, 0]))
        along_box, across_box = edges @ axes.T, edges @ across.T
        extents = np.column_stack((np.ptp(along_box, axis=0), np.ptp(across_box, axis=0)))
        index = np.argmin(np.prod(extents, axis=1))
        if np.any(abs(np.sort(extents[index]) - footprint) > .008):
            return None
        mid_a = .5 * (along_box[:, index].min() + along_box[:, index].max())
        mid_b = .5 * (across_box[:, index].min() + across_box[:, index].max())
        xy = mid_a * axes[index] + mid_b * across[index]
    return np.r_[xy, bottom]


@dataclass
class Detection:
    kind: str
    xyz: np.ndarray
    masks: dict = field(default_factory=dict)


def detect_frame(rgb, depth, camera, shelf_z):
    """Return detections and pixel masks for one calibrated, world-fixed RGB-D camera."""
    depth = np.asarray(depth).squeeze()
    pose, k = camera.world_matrix, camera.intrinsics
    rows, cols = np.ogrid[:depth.shape[0], :depth.shape[1]]
    ray_z = (cols-k[0, 2])*pose[2, 0]/k[0, 0] + (rows-k[1, 2])*pose[2, 1]/k[1, 1] + pose[2, 2]
    elevation = ray_z*depth + pose[2, 3] - shelf_z
    foreground = np.isfinite(depth) & (depth > camera.near) & (elevation > .0015) & (elevation < .178)
    components, _ = ndimage.label(foreground, structure=np.ones((3, 3), dtype=bool))
    detections = []
    for index, region in enumerate(ndimage.find_objects(components), start=1):
        mask = components[region] == index
        row, col = np.nonzero(mask)
        if len(row) < 20:
            continue
        row += region[0].start
        col += region[1].start
        top = np.max(elevation[row, col])
        red, green, blue = np.asarray(rgb)[row, col, :3].astype(np.int16).T
        if abs(top - HEIGHTS["cola"]) <= .004:
            kind = "cola"
            # A visible red can body or lip distinguishes the can from similarly sized fixtures.
            colored = (red > 1.5*green+10) & (red > 1.5*blue+10)
            if np.mean(colored) < .025:
                continue
        elif abs(top - HEIGHTS["gopizza"]) <= .004:
            kind = "gopizza"
            colored = (red > green+20) & (green > blue+10)
            if np.mean(colored) < .20:
                continue
        elif abs(top - HEIGHTS["breadbag"]) <= .004:
            kind = "breadbag"
        else:
            continue
        z = depth[row, col]
        optical = np.column_stack(((col-k[0, 2])*z/k[0, 0], (row-k[1, 2])*z/k[1, 1], z))
        xyz = _center(optical @ pose[:3, :3].T + pose[:3, 3], kind, shelf_z)
        if xyz is not None:
            pixel_mask = np.zeros(depth.shape, dtype=bool)
            pixel_mask[region] = mask
            detections.append(Detection(kind, xyz, {camera.name: pixel_mask}))
    return detections


def _match(first, second, max_distance):
    """Find one-to-one, same-kind matches within a world-space distance gate."""
    if not first or not second:
        return []
    cost = np.linalg.norm(np.array([d.xyz for d in first])[:, None, :]
                          - np.array([d.xyz for d in second])[None, :, :], axis=2)
    same_kind = np.equal.outer([d.kind for d in first], [d.kind for d in second])
    allowed = same_kind & (cost <= max_distance)
    rows, cols = linear_sum_assignment(np.where(allowed, cost, 1e6))
    return [(i, j) for i, j in zip(rows, cols) if allowed[i, j]]


class ShelfTracker:
    """Persistent shelf tracks; create a new tracker when resetting the order."""

    def __init__(self):
        self._tracks = {}
        self._counts = {}
        self.masks = {}

    def retire(self, track_id):
        del self._tracks[track_id]
        for masks in self.masks.values():
            masks.pop(track_id, None)

    def update(self, overhead, oblique):
        detections = list(overhead)
        paired = _match(overhead, oblique, .025)
        for i, j in paired:
            detections[i] = Detection(overhead[i].kind, overhead[i].xyz, {**overhead[i].masks, **oblique[j].masks})
        seen = {j for _, j in paired}
        detections.extend(d for j, d in enumerate(oblique) if j not in seen)
        detections.sort(key=lambda d: (d.kind, d.xyz[1], d.xyz[0]))

        ids = list(self._tracks)
        matches = _match(list(self._tracks.values()), detections, .10)
        assigned = {j: ids[i] for i, j in matches}
        self.masks = {}
        visible = {}
        for j, detection in enumerate(detections):
            track_id = assigned.get(j)
            if track_id is None:
                n = self._counts.get(detection.kind, 0) + 1
                self._counts[detection.kind] = n
                track_id = detection.kind if n == 1 else f"{detection.kind}_{n}"
            self._tracks[track_id] = Detection(detection.kind, detection.xyz.copy())
            visible[track_id] = detection.xyz.copy()
            for camera, mask in detection.masks.items():
                self.masks.setdefault(camera, {})[track_id] = mask
        return visible

    def observe(self, sim, shelf_z):
        cameras = [sim._camera_for(name) for name in ("shelf_overhead", "shelf_oblique")]
        renderer = sim.make_renderer("tiled", cameras=cameras, channels=["rgb", "depth"])
        try:
            frames = renderer.render(sim.state)
            detections = [detect_frame(frames[c.name]["rgb"], frames[c.name]["depth"], c, shelf_z) for c in cameras]
            return self.update(*detections)
        finally:
            renderer.close()
