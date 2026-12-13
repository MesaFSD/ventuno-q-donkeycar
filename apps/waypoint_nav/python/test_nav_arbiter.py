"""Tests for nav/arbiter.py. Run: python3 test_nav_arbiter.py"""
from nav.arbiter import arbitrate
from nav.types import Command
from testutil import check, done

P = Command(-30, 12, "PATH")   # path wants a left turn at 12%

c = arbitrate(P, None, False)
check((c.steer_pct, c.thr_pct) == (-30, 12), "no avoider in use -> path command unchanged")
c = arbitrate(P, None, True)
check(c.thr_pct == 0 and c.reason.startswith("STOP"), "require_avoid and no data -> STOP")
c = arbitrate(P, (0, 0, "STOP: obstacle 0.80 m"), True)
check(c.thr_pct == 0 and c.steer_pct == 0, "avoider STOP -> STOP")
c = arbitrate(P, (55, 9, "AVOID RIGHT"), True)
check(c.steer_pct == 55 and c.thr_pct == 9, "AVOID -> avoider steering, lower throttle")
c = arbitrate(P, (0, 7, "CLEAR"), True)
check(c.steer_pct == -30 and c.thr_pct == 7, "CLEAR -> path steering, lower throttle")
c = arbitrate(Command(-30, 5, "PATH"), (0, 12, "CLEAR"), True)
check(c.thr_pct == 5, "never more throttle than the path asked for")

# side guard: something 0.9 m on the LEFT, path wants LEFT -> blocked
c = arbitrate(P, (0, 12, "CLEAR"), True, zones=(0.9, 5.0, 5.0), side_guard_m=1.2)
check(c.steer_pct == 0 and "guard L" in c.reason, "side guard blocks turning toward a close left side")
c = arbitrate(Command(30, 12, "PATH"), (0, 12, "CLEAR"), True, zones=(0.9, 5.0, 5.0), side_guard_m=1.2)
check(c.steer_pct == 30, "side guard allows turning AWAY from the close side")

# hold after avoiding right (obstacle was left): no left turns
c = arbitrate(P, (0, 12, "CLEAR"), True, hold_dir=+1)
check(c.steer_pct == 0 and "hold" in c.reason, "hold after AVOID RIGHT blocks left turns")
c = arbitrate(Command(20, 12, "PATH"), (0, 12, "CLEAR"), True, hold_dir=-1)
check(c.steer_pct == 0, "hold after AVOID LEFT blocks right turns")

# wall push is added
c = arbitrate(Command(10, 12, "PATH"), (30, 12, "CLEAR +wall left"), True)
check(c.steer_pct == 40 and "+wall left" in c.reason, "'+wall' push is added to path steering")
c = arbitrate(Command(90, 12, "PATH"), (30, 12, "CLEAR +wall left"), True)
check(c.steer_pct == 100, "result is clamped to 100")

done()
