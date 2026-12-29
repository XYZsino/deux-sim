"""Whole-box reservations and right-hand pickup choices for the classic tray."""
from itertools import combinations, permutations
from math import dist

import numpy as np


def customer_layout(centers, half_sizes):
    """Check a clear left/right divide and connected rows or columns within each kind."""
    bags = [n for n in centers if n.startswith("bread")]
    sweets = [n for n in centers if n.startswith("mochi")]
    if bags and sweets:
        bag_edge = max(centers[n][1]+half_sizes[n][1] for n in bags)
        sweet_edge = min(centers[n][1]-half_sizes[n][1] for n in sweets)
        if sweet_edge-bag_edge < .004:
            return False
    def adjacent(i, j):
        delta = np.abs(np.subtract(centers[i], centers[j]))
        return min(delta) <= .020 and max(delta) <= .180

    for group in (bags, sweets):
        remaining = set(group)
        frontier = [remaining.pop()] if remaining else []
        while frontier:
            current = frontier.pop()
            neighbors = {n for n in remaining if adjacent(current, n)}
            remaining -= neighbors
            frontier.extend(neighbors)
        if remaining:
            return False
    return True


def plan_box_layout(positions, half_sizes, center, edge, *, keep_exit_clear=False):
    """Enumerate upright placements, then jointly rank assignment and pickup order."""
    names = tuple(positions)
    bags = [n for n in names if n.startswith("bread")]
    sweets = [n for n in names if n not in bags]
    # Reserve the left strip for mochi, including when three bags need two rows.
    bag_slots = [(-.064, -.098), (.067, 0.), (-.064, .095), (-.023, -.105), (-.023, .05)]
    if keep_exit_clear and len(bags) == 1:
        # Give the retreating hand extra clearance from the estimated bag pose.
        bag_slots = [(x, y) for x, y in bag_slots if y < 0]
    if len(bags) == 3:
        bag_slots = [(x, y) for x in (-.064, .067) for y in (-.105, .050)]
    sweet_slots = [(.069, .171), (-.057, .171), (-.057, .065), (.067, .065)]
    best = None
    for bag_xy in permutations(bag_slots, len(bags)):
        for sweet_xy in permutations(sweet_slots, len(sweets)):
            offsets = dict(zip(bags+sweets, bag_xy+sweet_xy))
            if any(np.any(np.abs(offsets[n])+half_sizes[n] > edge-.005) for n in names):
                continue
            if not customer_layout(offsets, half_sizes):
                continue
            for i, j in combinations(names, 2):
                separation = np.abs(np.subtract(offsets[i], offsets[j]))-half_sizes[i]-half_sizes[j]
                gap = .024 if i in bags and j in bags else .016
                if max(separation) < gap:
                    break
            else:
                goals = {n: center[:2]+offsets[n] for n in names}
                score, order = select_pick_order(positions, goals)
                # Preserve the left strip for small packages and avoid tall bags in the approach corridor.
                score = (score[0], sum(y < .14 for _, y in sweet_xy),
                         sum(abs(x+.023) > .01 for x, _ in bag_xy), score[1], score[2])
                if best is None or score < best[0]:
                    best = score, {n: goals[n] for n in order}
    if best is None:
        raise RuntimeError("No complete layout fits the box")
    return best[1]


def select_pick_order(positions, goals):
    """Penalize reaching over an obstacle on the tray or a packed bag in the box."""
    multi = sum(n.startswith("bread") for n in positions) > 1

    def cost(order):
        blocked = crossings = 0
        travel = 0.
        for k, n in enumerate(order):
            x, y = positions[n][:2]
            u, v = goals[n]
            # A low mochi in front need not obstruct a high pinch on a bag fold.
            blocked += any((m.startswith("bread") or n.startswith("mochi"))
                           and positions[m][0] < x-.055 and abs(positions[m][1]-y) < .095
                           for m in order[k+1:])
            crossings += sum(m.startswith("bread") and goals[m][0] < u and abs(goals[m][1]-v) < .085
                             for m in order[:k])
            travel += dist((x, y), (u, v))
            if k:
                travel += dist(goals[order[k-1]], (x, y))
        right_first = sum((len(order)-k)*(positions[n][1]+goals[n][1]) for k, n in enumerate(order))
        bag_delay = sum(k for k, n in enumerate(order) if n.startswith("bread"))
        # With several tall bags, clear the tray exit before reaching across it.
        if multi:
            return blocked, 0, travel + 1.5*right_first + .2*bag_delay + .1*crossings
        return blocked, crossings, travel + .75*right_first + .4*bag_delay

    order = min(permutations(positions), key=cost)
    return cost(order), order


def _approaches():
    return [(0, (0., 0., 0.), False), (0, (0., 0., 0.), True),
            (0, (-.012, 0., -.004), True), (-16, (0., 0., 0.), True),
            (16, (0., 0., 0.), True), (0, (.009, 0., -.004), True),
            (-32, (0., 0., 0.), True), (32, (0., 0., 0.), True),
            (0, (-.024, 0., -.003), True), (-32, (-.016, .012, 0.), True),
            (32, (-.016, -.012, 0.), True)]


def grasp_bread(neighbors, multi):
    choices = _approaches()
    if any(x > .055 and abs(y) < .135 for x, y in neighbors):
        choices.insert(0, (0, (.007, 0., -.003), multi))
    return choices


def grasp_mochi(neighbors):
    choices = _approaches()
    offsets = ((-.012, -.014), (-.022, -.018), (-.026, -.023), (-.033, -.025), (-.024, -.034))
    choices.extend((angle, (x, y, -.002), True) for x, y in offsets for angle in (24, 32, 40, 16))
    if len(neighbors):
        x, y = min(neighbors, key=lambda p: np.linalg.norm(p))
        if abs(x) < .115 and abs(y) < .13:
            side = -1 if y > 0 else 1
            choices.insert(0, (16*side, (-.008, .008*side, -.002), True))
    return choices
