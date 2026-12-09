"""World-frame furniture proxies and collision-free planar waypoints."""
from heapq import heappop, heappush
from functools import lru_cache
from math import hypot, sqrt
import numpy as np
from scipy.ndimage import distance_transform_edt
from shapely import intersects_xy
from shapely.geometry import box, LineString, MultiPoint, Point
from shapely.ops import unary_union
import robosimstudio as rss

# Footprints bound the FBX seats, tabletops and vertical faces, in metres.
# Box columns conservatively enclose the feet and the space below seats.
def furniture():
    rows=[
        ("west_bench",.03,-12.20,1.18,-8.50,.64),
        ("south_bench",1.18,-12.14,4.02,-11.60,.64),
        ("window_bar",.63,-5.41,6.03,-4.91,.83),
        ("return_cart",4.18,-8.33,4.60,-8.01,.82),
        ("west_column",.63,-8.50,1.43,-7.55,3.20),
        ("south_wall",.0,-12.25,6.65,-12.20,3.15),
        ("west_wall",-.02,-12.2,.04,-4.91,3.15),
        ("north_wall",.03,-4.92,6.68,-4.86,3.15),
        ("east_wall",6.58,-12.2,6.66,-4.9,2.65),
        ("red_wall",3.29,-11.99,6.80,-11.93,3.09),
        ("red_bench",4.85,-11.98,6.33,-11.53,.57),
        ("service_cabinet",6.03,-8.21,6.58,-7.17,.99),
    ]
    for label, xs, y in [
        ("south_seat",[1.805,2.35,2.905,3.455],-8.70),
        ("north_seat",[1.815,2.36,2.915,3.46],-7.34),
        ("window_seat",[1.365,1.915,2.465,3.015,3.565,4.115,4.665,5.215],-5.57),
    ]:
        for i,x in enumerate(xs):
            rows.append((f"{label}_{i}",x-.18,y-.18,x+.18,y+.18,.51))
    return rows

def configure(scene, origin, goal):
    rows=furniture()
    for name,x0,y0,x1,y1,top in rows:
        scene.add(rss.slab(name=name,at=((x0+x1)/2,(y0+y1)/2,(top+.09)/2),
                           half=((x1-x0)/2,(y1-y0)/2,(top-.09)/2),visible=False))
    # Existing physical table and pickup counter, including its front lip.
    bounds=[box(x0,y0,x1,y1) for _,x0,y0,x1,y1,_ in rows]
    bounds += [box(1.4281,-8.5002,3.9281,-7.5502),
               box(origin[0]+.41,origin[1]-1.47,origin[0]+1.79,origin[1]+1.47)]
    start = np.asarray(origin[:2])
    # Old GUI routines use entry 1 as their shelf retreat; the live planner has no fixed retreat.
    retreat = start + [-.26, 0.]
    costmap = PlanarCostmap(bounds)
    if not costmap.segment_clear(np.r_[start, 0.], np.r_[retreat, 0.]):
        raise ValueError("Shelf retreat intersects furniture")
    route = costmap.plan(np.r_[retreat, 0.], np.r_[goal, 0.])
    return [start, *[p[:2] for p in route]], bounds


class PlanarCostmap:
    """Inflated world-frame grid for mobile-base transit and oriented docking."""

    # Chassis extents in base coordinates, measured from the mobile robot geometry.
    corners = np.array([[-.321, -.264], [-.321, .264], [.326, -.264], [.326, .264]])
    margin = .032

    def __init__(self, bounds, *, extent=None, resolution=.04):
        self.active_route = ()
        self.obstacles = list(bounds)
        if extent is None:
            extent = unary_union(self.obstacles).bounds
        if not np.isfinite(resolution) or resolution <= 0 or not np.all(np.isfinite(extent)):
            raise ValueError("Invalid costmap resolution or extent")
        x0, y0, x1, y1 = extent
        if x1 <= x0 or y1 <= y0:
            raise ValueError("Empty costmap extent")
        self.extent = box(x0, y0, x1, y1)
        self.resolution = resolution
        self.x = np.arange(x0, x1, resolution)
        self.y = np.arange(y0, y1, resolution)
        self.radius = np.max(np.linalg.norm(self.corners, axis=1)) + self.margin
        inflation = self.radius / np.cos(np.pi/64)
        self.turn_obstacles = unary_union([o.buffer(inflation, quad_segs=16) for o in self.obstacles])
        self.xx, self.yy = np.meshgrid(self.x, self.y)
        # Half a cell diagonal keeps the entire traversed grid cell outside the padded footprint.
        blocked = intersects_xy(self.turn_obstacles.buffer(resolution/sqrt(2)), self.xx, self.yy)
        clearance = distance_transform_edt(~blocked) * resolution
        self.costs = np.where(blocked, np.inf, 1. + np.maximum(0., (.18-clearance)/.18))
        self._oriented = lru_cache(maxsize=32)(self._make_oriented)

    def _make_oriented(self, yaw):
        c, s = np.cos(yaw), np.sin(yaw)
        corners = self.corners @ np.array([[c, s], [-s, c]])
        # Configuration-space obstacle = furniture footprint minus the rotated base footprint.
        inflated = []
        for obstacle in self.obstacles:
            boundary = np.asarray(obstacle.exterior.coords)[:-1]
            points = (boundary[:, None, :] - corners[None, :, :]).reshape(-1, 2)
            inflated.append(MultiPoint(points).convex_hull.buffer(self.margin/np.cos(np.pi/64), quad_segs=16))
        return unary_union(inflated)

    def pose_clear(self, pose):
        p = np.asarray(pose, dtype=float)
        if p.shape != (3,) or not np.isfinite(p).all():
            return False
        xy = Point(p[:2])
        return self.extent.covers(xy) and self._oriented(float(p[2])).disjoint(xy)

    def segment_clear(self, start, end):
        a, b = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
        if not self.pose_clear(a) or not self.pose_clear(b):
            return False
        moving = np.linalg.norm(b[:2]-a[:2]) > 1e-8
        turn = abs(self._angle_delta(b[2], a[2])) > 1e-8
        if turn:
            return not moving and self.turn_obstacles.disjoint(Point(a[:2]))
        return not moving or self._oriented(float(a[2])).disjoint(LineString([a[:2], b[:2]]))

    @staticmethod
    def _angle_delta(goal, start):
        return float(np.arctan2(np.sin(goal-start), np.cos(goal-start)))

    def _connect(self, pose):
        """Choose the nearest full-clearance grid point reachable at this measured heading."""
        distances = np.where(np.isfinite(self.costs), (self.xx-pose[0])**2 + (self.yy-pose[1])**2, np.inf)
        oriented = self._oriented(float(pose[2]))
        for flat in np.argsort(distances, axis=None):
            row, col = np.unravel_index(flat, distances.shape)
            if not np.isfinite(distances[row, col]):
                break
            pos = [self.x[col], self.y[row]]
            if distances[row, col] < 1e-14 or oriented.disjoint(LineString([pose[:2], pos])):
                return int(row), int(col)
        raise ValueError(f"No collision-free connection to transit grid from {pose.tolist()}")

    def _grid_path(self, start, end):
        h, w = self.costs.shape
        previous = {start: None}
        scores = {start: 0.}
        queue = [(0., 0., start)]
        while queue:
            _, cost, cell = heappop(queue)
            if cost != scores[cell]:
                continue
            if cell == end:
                points = []
                while cell is not None:
                    iy, ix = cell
                    points.append(np.array([self.x[ix], self.y[iy]]))
                    cell = previous[cell]
                return points[::-1]
            iy, ix = cell
            for dy, dx in ((-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)):
                ny, nx = iy+dy, ix+dx
                if not (0 <= ny < h and 0 <= nx < w):
                    continue
                diagonal = bool(dx and dy)
                if diagonal and not np.isfinite(self.costs[iy,nx] + self.costs[ny,ix]):
                    continue
                nxt = (ny,nx)
                distance = sqrt(2) if diagonal else 1.
                candidate = cost + distance * (self.costs[iy,ix] + self.costs[ny,nx]) / 2
                if candidate < scores.get(nxt, np.inf):
                    scores[nxt] = candidate
                    previous[nxt] = cell
                    heappush(queue, (candidate + hypot(ny-end[0], nx-end[1]), candidate, nxt))
        raise ValueError("No route through the inflated café costmap")

    def plan(self, start, goal):
        """Return exact dock endpoints and collision-checked XY or in-place yaw waypoints."""
        a, b = np.array(start, dtype=float), np.array(goal, dtype=float)
        if not self.pose_clear(a):
            raise ValueError(f"Blocked base start pose: {a}")
        if not self.pose_clear(b):
            raise ValueError(f"Blocked base goal pose: {b}")
        b[2] = a[2] + self._angle_delta(b[2], a[2])
        if self.segment_clear(a, b):
            return [a, b]
        turn_at_start = np.r_[a[:2], b[2]]
        if self.segment_clear(a, turn_at_start) and self.segment_clear(turn_at_start, b):
            return [a, turn_at_start, b]
        first = self._connect(a)
        pivot = np.array([self.x[first[1]], self.y[first[0]]])
        pivot_before, pivot_after = np.r_[pivot, a[2]], np.r_[pivot, b[2]]
        if self.segment_clear(pivot_after, b):
            return [a, pivot_before, pivot_after, b]
        nodes = self._grid_path(first, self._connect(b))
        # String-pull the grid route with the same worst-case heading clearance used for turns.
        route = [a, np.r_[nodes[0], a[2]], np.r_[nodes[0], b[2]]]
        i = 0
        while i < len(nodes)-1:
            j = len(nodes)-1
            while j > i+1 and self.turn_obstacles.intersects(LineString([nodes[i],nodes[j]])):
                j -= 1
            route.append(np.r_[nodes[j], b[2]])
            i = j
        route.append(b)
        result = [route[0]]
        for p in route[1:]:
            if not np.allclose(p, result[-1], atol=1e-8, rtol=0):
                result.append(p)
        if not all(self.segment_clear(u, v) for u, v in zip(result, result[1:])):
            raise ValueError("Costmap generated a blocked base segment")
        return result


def drive_to(motion, origin, costmap, goal, *, check=None, seconds_per_meter=5., turn_seconds=5.):
    """Follow a costmap path with position-controlled XY and yaw drives; goal uses world metres/radians."""
    axes = motion.axes[:3]
    origin = np.asarray(origin)[:2]
    start = motion.measured(axes)
    start[:2] += origin
    route = costmap.plan(start, goal)
    print(f"base costmap path: {[p.round(3).tolist() for p in route]}", flush=True)
    costmap.active_route = route
    try:
        for previous, target in zip(route, route[1:]):
            distance = np.linalg.norm(target[:2] - previous[:2])
            if distance > 1e-8:
                yield from motion.move(axes[:2], target[:2]-origin, max(.15, distance*seconds_per_meter),
                                       check=check, tolerance=.025)
            else:
                angle = target[2]-previous[2]
                if abs(angle) > 1e-8:
                    yield from motion.move(axes[2], target[2], max(.15, abs(angle)*turn_seconds/(2*np.pi/3)),
                                           check=check, tolerance=.04)
    finally:
        costmap.active_route = ()
