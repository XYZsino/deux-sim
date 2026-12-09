"""Exercise A*, oriented docking, collision rejection and measured base plan execution."""
import numpy as np
from shapely.geometry import box

from cafe_navigation import PlanarCostmap, configure, drive_to


def check():
    costmap = PlanarCostmap([box(-.3,-1.,.3,1.)], extent=(-3,-3,3,3), resolution=.06)
    start, goal = [-2.,0.,0.], [2.,0.,0.]
    assert not costmap.segment_clear(start, goal)
    route = costmap.plan(start, goal)
    assert len(route) > 2 and np.allclose(route[0], start) and np.allclose(route[-1], goal)
    assert all(costmap.segment_clear(a,b) for a,b in zip(route, route[1:]))
    assert any(abs(p[1]) > 1.25 for p in route)
    assert not costmap.pose_clear([0,0,0])
    try:
        costmap.plan(start, [0,0,0])
    except ValueError:
        pass
    else:
        raise AssertionError("Planned into a blocked goal")
    divided = PlanarCostmap([box(-.1,-3,.1,3)], extent=(-2,-2,2,2))
    try:
        divided.plan(start, goal)
    except ValueError:
        pass
    else:
        raise AssertionError("Crossed a wall blocking the entire map")

    origin = [5.06, -10.055, .09]
    table = np.array([4.12, -8.93, 2.08])
    dock = np.array([5.09, -10., .015])
    _, blocks = configure(type("Scene", (), {"add": lambda self, slab: None})(), origin, table[:2])
    cafe = PlanarCostmap(blocks)
    assert cafe.pose_clear(dock)
    assert not cafe.segment_clear(dock, [*dock[:2], np.pi/2])
    route = cafe.plan(dock, table)
    assert all(cafe.segment_clear(a,b) for a,b in zip(route, route[1:]))
    assert any(np.allclose(u[:2], v[:2]) and abs(u[2]-v[2])>.1 for u,v in zip(route,route[1:]))
    assert all(cafe.segment_clear(a,b) for a,b in zip(route[::-1],route[-2::-1]))

    class Drives:
        axes = np.arange(4)

        def __init__(self):
            self.q = dock.copy()
            self.q[:2] -= origin[:2]

        def measured(self, indices):
            return self.q[indices].copy()

        def move(self, indices, goals, seconds, *, check, tolerance):
            assert seconds > 0
            self.q[indices] = goals
            yield

    drives = Drives()
    list(drive_to(drives, origin, cafe, table))
    assert np.allclose(drives.q, np.r_[table[:2]-origin[:2], table[2]])


if __name__ == "__main__":
    check()
    print("Inflated costmap, obstacle detour, dock headings and measured base drive passed.")
