"""Checks ros/turn_math.py. Run: python3 ros/test_turn.py"""

from turn_math import turn_command, turn_error, update_integral


def close(got, want):
    """True if two numbers agree to within 0.001."""
    return got is not None and abs(got - want) < 1e-3


def settles(wanted):
    """Run the controller against a pretend car with a sticky turn; return the turn rate it ends up at."""
    measured, integral = 0.0, 0.0
    for _ in range(500):  # 10 seconds
        error = turn_error(wanted, measured)
        integral = update_integral(integral, error, 0.02, 1.0)
        command = turn_command(wanted, error, integral, 0.5, 2.0, 2.5)
        drag = 0.3 if command > 0 else -0.3  # tyres scraping the floor
        target = command - drag if abs(command) > 0.3 else 0.0
        measured += (target - measured) * 0.2
    return measured


CASES = {
    "turn_error": [
        ("turning too slowly", lambda: turn_error(0.5, 0.3), 0.2),
        ("turning too fast", lambda: turn_error(0.5, 0.7), -0.2),
        ("right turn, too slow", lambda: turn_error(-0.5, -0.3), -0.2),
    ],
    "update_integral": [
        ("adds error x time", lambda: update_integral(0.1, 0.2, 0.5, 1.0), 0.2),
        ("can go down", lambda: update_integral(0.1, -0.4, 0.5, 1.0), -0.1),
        ("stops at +limit", lambda: update_integral(0.9, 1.0, 1.0, 1.0), 1.0),
        ("stops at -limit", lambda: update_integral(-0.9, -1.0, 1.0, 1.0), -1.0),
    ],
    "turn_command": [
        ("no error: send what was asked", lambda: turn_command(0.5, 0.0, 0.0, 0.5, 2.0, 2.5), 0.5),
        ("adds both pushes", lambda: turn_command(0.5, 0.2, 0.1, 0.5, 2.0, 2.5), 0.8),
        ("right turn", lambda: turn_command(-0.5, -0.2, -0.1, 0.5, 2.0, 2.5), -0.8),
        ("stops at the limit", lambda: turn_command(2.0, 1.0, 1.0, 0.5, 2.0, 2.5), 2.5),
        ("no turn asked", lambda: turn_command(0.0, 0.1, 0.3, 0.5, 2.0, 2.5), 0.0),
    ],
    "All together (pretend car)": [
        ("reaches a gentle left turn", lambda: settles(0.5), 0.5),
        ("reaches a right turn", lambda: settles(-1.0), -1.0),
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
        except Exception as exc:  # show what broke instead of stopping
            ok, detail = False, f"  error: {exc!r}"
        failures += not ok
        print(f"  {'pass' if ok else 'FAIL'}  {name}{detail}")
print("\nAll tests pass." if not failures else f"\n{failures} test(s) still failing.")
