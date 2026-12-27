"""Checks ros/odom_math.py. Run: python3 ros/test_odometry.py"""

import math

from odom_math import heading_change, update_pose, wheel_distance


def close(got, want):
    """True if two numbers, or two tuples of numbers, agree to within 1 mm / 0.001 rad."""
    if isinstance(want, tuple):
        return len(got) == len(want) and all(close(g, w) for g, w in zip(got, want))
    return got is not None and abs(got - want) < 1e-3


def square_drive():
    """Drive a 1 m square in small steps and return where the car thinks it ended up."""
    pose = (0.0, 0.0, 0.0)
    for _ in range(4):
        for _ in range(100):
            pose = update_pose(*pose, 0.01, 0.0)
        for _ in range(90):
            pose = update_pose(*pose, 0.0, math.radians(1))
    return pose


CASES = {
    "TODO 1  wheel_distance": [
        ("one full turn", lambda: wheel_distance(2 * math.pi, 0.0, 0.04), 0.25133),
        ("backwards", lambda: wheel_distance(1.0, 3.0, 0.04), -0.08),
        ("no movement", lambda: wheel_distance(5.0, 5.0, 0.04), 0.0),
    ],
    "TODO 2  heading_change": [
        ("turning left", lambda: heading_change(1.0, 0.5), 0.5),
        ("turning right", lambda: heading_change(-2.0, 0.1), -0.2),
    ],
    "TODO 3  update_pose": [
        ("straight ahead", lambda: update_pose(0, 0, 0, 1.0, 0.0), (1.0, 0.0, 0.0)),
        ("facing left (+y)", lambda: update_pose(1, 1, math.pi / 2, 0.5, 0.0), (1.0, 1.5, math.pi / 2)),
        ("reversing", lambda: update_pose(0, 0, 0, -0.3, 0.0), (-0.3, 0.0, 0.0)),
        ("turning on the spot", lambda: update_pose(2, 3, 0, 0.0, 0.4), (2.0, 3.0, 0.4)),
        ("heading wraps past +pi", lambda: update_pose(0, 0, 3.1, 0.0, 0.1), (0.0, 0.0, 3.2 - 2 * math.pi)),
        ("1 m square returns home", square_drive, (0.0, 0.0, 0.0)),
    ],
}

failures = 0
for title, cases in CASES.items():
    print(title)
    for name, call, want in cases:
        try:
            got = call()
            ok = close(got, want)
            detail = "" if ok else f"  expected {want}, got {got}"
        except NotImplementedError:
            ok, detail = False, "  not written yet"
        except Exception as exc:  # show the learner what broke instead of stopping
            ok, detail = False, f"  error: {exc!r}"
        failures += not ok
        print(f"  {'pass' if ok else 'FAIL'}  {name}{detail}")
print("\nAll tests pass." if not failures else f"\n{failures} test(s) still failing.")
