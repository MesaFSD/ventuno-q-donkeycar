"""Tests for nav/speed.py. Run: python3 test_nav_speed.py"""
import math

from nav.config import NavConfig
from nav.speed import SpeedController, target_speed
from nav.waypoints import Path
from testutil import check, done

cfg = NavConfig()

line = Path([(0, 0), (40, 0)], [None, None], 0.25)
check(abs(target_speed(line, 10.0, cfg) - cfg.cruise_mps) < 1e-9, "straight: cruise speed")
check(target_speed(line, line.length, cfg) == 0.0, "at the end: 0")
v = target_speed(line, line.length - 0.5, cfg)
check(abs(v - math.sqrt(2 * cfg.decel_mps2 * 0.5)) < 1e-6, "0.5 m before the end: sqrt(2 a d) = %.3f" % v)

fast = Path([(0, 0), (40, 0)], [5.0, 5.0], 0.25)
check(abs(target_speed(fast, 10.0, cfg) - cfg.max_mps) < 1e-9, "waypoint speed is capped at max_mps")
slow = Path([(0, 0), (40, 0)], [0.4, 0.4], 0.25)
check(abs(target_speed(slow, 10.0, cfg) - 0.4) < 1e-9, "waypoint speed below cruise is used")

# tight circle R = 0.6 m: v <= sqrt(a / k) = sqrt(1.0 * 0.6) = 0.77
R = 0.6
xy = [(R * math.cos(math.radians(a)), R * math.sin(math.radians(a))) for a in range(0, 361, 5)]
c = Path(xy, [None] * len(xy), 0.05)
v = target_speed(c, 0.5, cfg)
check(v < 0.85, "tight curve ahead slows the target (%.2f m/s)" % v)

sc = SpeedController(cfg)
outs = []
for vt, vn in [(1.0, 0.0), (1.0, 0.5), (1.0, 1.0), (1.0, 2.0), (1.5, 0.0), (0.3, 0.0), (0.0, 1.0)]:
    for _ in range(100):
        outs.append(sc.throttle(vt, vn, 0.05))
check(all(0 <= o <= cfg.auto_fwd_cap_pct for o in outs), "throttle always 0..AUTO cap (%d)" % cfg.auto_fwd_cap_pct)
check(SpeedController(cfg).throttle(0.0, 0.5, 0.05) == 0, "target 0 -> throttle 0")
check(SpeedController(cfg).throttle(0.2, 0.2, 0.05) >= cfg.min_move_pct, "small target still gets at least min_move")
check(SpeedController(cfg).throttle(1.5, 0.0, 0.05) == cfg.auto_fwd_cap_pct, "big error -> exactly the cap, not more")

done()
