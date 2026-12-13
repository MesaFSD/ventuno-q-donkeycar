"""Tiny test helper shared by test_nav_*.py (same style as drive_fsd's tests)."""
fails = [0]


def check(cond, msg):
    print(("ok:   " if cond else "FAIL: ") + msg)
    if not cond:
        fails[0] += 1


def done():
    print("\n%d FAILED" % fails[0] if fails[0] else "\nALL PASSED")
    raise SystemExit(1 if fails[0] else 0)
