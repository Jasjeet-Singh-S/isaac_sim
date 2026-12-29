"""Checks ros/frontiers.py on small made-up maps. Run: python3 ros/test_frontiers.py"""

import numpy as np

import frontiers


def room(open_right=True):
    """A 40 x 60 cell walled room; if open_right, its right part is still unexplored."""
    grid = np.zeros((40, 60), dtype=np.int8)
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 100
    if open_right:
        grid[:, 40:] = -1
    return grid


found = frontiers.find(room(), (20, 10))
assert len(found) == 1, found
steps, goal, centre = found[0]
assert centre[1] == 39 and 15 <= centre[0] <= 25, centre
assert 30 <= goal[1] <= 39 and 25 <= steps <= 45, (goal, steps)
assert frontiers.find(room(open_right=False), (20, 10)) == [], "a finished map has no frontiers"

walled = room()
walled[:, 25] = 100  # a wall between the car and the unexplored part
assert frontiers.find(walled, (20, 10)) == [], "unreachable frontiers are skipped"
walled[18:21, 25] = 0  # a 3-cell slit is too narrow for the car
assert frontiers.find(walled, (20, 10)) == [], "narrow gaps are not driven through"
walled[10:30, 25] = 0
assert len(frontiers.find(walled, (20, 10))) == 1, "a wide doorway is"

assert len(frontiers.find(room(), (2, 2))) == 1, "a car close to a wall still finds its way"
print("All tests pass.")
