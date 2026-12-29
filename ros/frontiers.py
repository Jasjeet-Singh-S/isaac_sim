"""Finds where to drive next when exploring: the edges between mapped floor and unexplored space.

A "frontier" is a free cell next to an unknown one. Pure functions on the map grid, no ROS, so they can be
tested on their own: python3 ros/test_frontiers.py
Grid values are those of a ROS OccupancyGrid: -1 unknown, 0 free, 100 occupied. Cells are (row, column).
"""

from collections import deque

import numpy as np

STEPS4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
STEPS8 = STEPS4 + ((1, 1), (1, -1), (-1, 1), (-1, -1))


def grow(mask, cells):
    """Return mask with every True area widened by `cells` in all directions."""
    for _ in range(cells):
        wide = mask.copy()
        wide[1:] |= mask[:-1]
        wide[:-1] |= mask[1:]
        tall = wide.copy()
        tall[:, 1:] |= wide[:, :-1]
        tall[:, :-1] |= wide[:, 1:]
        mask = tall
    return mask


def walking_distance(passable, start):
    """Return the number of steps from start to each passable cell (-1 where it cannot be reached)."""
    height, width = passable.shape
    distance = np.full(passable.shape, -1, dtype=np.int32)
    distance[start] = 0
    queue = deque([start])
    while queue:
        row, col = queue.popleft()
        for dr, dc in STEPS4:
            r, c = row + dr, col + dc
            if 0 <= r < height and 0 <= c < width and passable[r, c] and distance[r, c] < 0:
                distance[r, c] = distance[row, col] + 1
                queue.append((r, c))
    return distance


def clusters(frontier):
    """Group touching frontier cells; return a list of groups, each a list of cells."""
    left = set(map(tuple, np.argwhere(frontier)))
    groups = []
    while left:
        group = [left.pop()]
        for row, col in group:  # the list grows while we walk it
            for dr, dc in STEPS8:
                cell = (row + dr, col + dc)
                if cell in left:
                    left.remove(cell)
                    group.append(cell)
        groups.append(group)
    return groups


def nearest(mask, cell, radius):
    """Return the True cell of mask closest to `cell` within `radius` cells, or None."""
    row, col = cell
    top, side = max(row - radius, 0), max(col - radius, 0)
    found = np.argwhere(mask[top:row + radius + 1, side:col + radius + 1])
    if not len(found):
        return None
    found = found + (top, side)
    best = found[np.argmin(((found - (row, col)) ** 2).sum(axis=1))]
    return int(best[0]), int(best[1])


def find(grid, robot, clearance=4, min_size=8, reach=12):
    """List the frontiers the car can drive to, nearest first.

    grid: 2D array of map values. robot: the car's cell. clearance: cells to keep from walls.
    min_size: ignore frontiers with fewer cells (gaps in the scan). reach: how far from the frontier
    the car may stop. Returns (steps to drive, goal cell, frontier centre cell) tuples.
    """
    free = (grid >= 0) & (grid < 50)
    unknown = grid < 0
    beside_unknown = np.zeros_like(unknown)
    for axis, shift in ((0, 1), (0, -1), (1, 1), (1, -1)):
        rolled = np.roll(unknown, shift, axis)
        edge = [slice(None), slice(None)]
        edge[axis] = 0 if shift == 1 else -1
        rolled[tuple(edge)] = False  # np.roll wraps around; the map does not
        beside_unknown |= rolled
    passable = free & ~grow(grid >= 50, clearance)
    start = nearest(passable, robot, 2 * clearance + 4)  # the car itself may be close to a wall
    if start is None:
        return []
    distance = walking_distance(passable, start)
    found = []
    for group in clusters(free & beside_unknown):
        if len(group) < min_size:
            continue
        middle = np.mean(group, axis=0)
        centre = min(group, key=lambda cell: (cell[0] - middle[0]) ** 2 + (cell[1] - middle[1]) ** 2)
        goal = nearest(distance >= 0, centre, reach)
        if goal is not None:
            found.append((int(distance[goal]), goal, (int(centre[0]), int(centre[1]))))
    return sorted(found)
