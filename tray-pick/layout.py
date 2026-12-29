import math
import random

X, Y, Z = 5.70, -10.055, 1.110
WIDTH, DEPTH, RIM, FLOOR = .50, .232, .005, .004
NEAR = -.058
ITEM_WIDTH = {"bread": .129, "mochi": .079}


def packing_box_origin(box_width, right_shift=0.):
    return X, Y-(WIDTH+box_width)/2-.022-right_shift, Z


def scatter(rng, names, yaws):
    # Half extents include the wrappers. Keep the far corner within right-arm reach.
    order = sorted(names, key=lambda name: not name.startswith("bread"))
    for _ in range(200):
        placed = {}
        for name in order:
            bread = name.startswith("bread")
            for _ in range(70):
                yaw = rng.uniform(-4, 4) if bread else rng.uniform(-10, 10)
                a, b = (.051, .0645) if bread else (.0305, .0395)
                angle = math.radians(abs(yaw))
                dx = a*math.cos(angle)+b*math.sin(angle)
                dy = b*math.cos(angle)+a*math.sin(angle)
                limit = DEPTH/2-RIM-dx-.001
                x = rng.uniform(-limit, limit)
                if len(names) >= 3 and rng.random() < .65:
                    x = math.copysign(limit*rng.uniform(.92, 1.), x)
                top = (.138 if bread else .061) - max(0., x+.035)*.72
                y = rng.uniform(-WIDTH/2+RIM+dy+.005, top)
                if all(abs(x-u) > dx+hx+.003 or abs(y-v) > dy+hy+.022
                       for u, v, hx, hy, _ in placed.values()):
                    placed[name] = x, y, dx, dy, yaw
                    break
            else:
                break
        if len(placed) == len(names):
            if yaws is not None:
                yaws.update({name: placed[name][4] for name in names})
            return {name: (X+placed[name][0], Y+placed[name][1], Z+FLOOR+.001) for name in names}
    raise RuntimeError("Cannot fit packages within the tray and right-arm workspace")


def arrange(seed=None, *, packing=False, yaws=None, legacy=False):
    rng = random.Random(seed)
    bread = [f"bread_{i}" for i in range(1, 5)]
    mochi = [f"mochi_{i}" for i in range(1, 5)]
    rng.shuffle(bread)
    rng.shuffle(mochi)
    if packing:
        total = rng.randint(2, 4)
        bread_count = rng.randint(1, total-1)
        mochi_count = total-bread_count
        if not legacy:
            return scatter(rng, mochi[:mochi_count] + bread[:bread_count], yaws)
        # Older trajectory files stored only a seed, without an initial physics snapshot.
        z = Z+FLOOR+.001
        mochi_y = [-.18, -.067, .046][:mochi_count]
        bread_cells = [(-NEAR, -.18), (-NEAR, -.017), (NEAR, .135)][:bread_count]
        if total > 2:
            mochi_y = [y + rng.uniform(-.007, .007) for y in mochi_y]
            bread_cells = [(x, max(-.179, y + rng.uniform(-.007, .007))) for x, y in bread_cells]
        return {
            **{name: (X+NEAR-.003, Y+y, z) for name, y in zip(mochi, mochi_y)},
            **{name: (X+x, Y+y, z) for name, (x, y) in zip(bread, bread_cells)},
        }

    positions = {}
    for row, x in enumerate((NEAR, -NEAR)):
        start = row * 2
        names = bread[start:start+2] + mochi[start:start+2]
        rng.shuffle(names)
        widths = [ITEM_WIDTH[name.split("_")[0]] for name in names]
        gaps = [rng.uniform(.007, .011) for _ in range(len(names)-1)]
        if not names:
            continue
        # Keep the first pickup at the right-hand calibration point.
        edge = -.18 - widths[0]/2 if row == 0 else -(sum(widths) + sum(gaps))/2
        for i, (name, width) in enumerate(zip(names, widths)):
            offset = -.003 if row == 0 and i == 0 and name.startswith("mochi") else 0
            positions[name] = (X + x + offset, Y + edge + width/2, Z + FLOOR + .001)
            if i < len(gaps):
                edge += width + gaps[i]
    return positions
