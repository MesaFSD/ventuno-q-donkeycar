"""Tests for avoid.py. Run: python3 test_avoid.py   (no camera or board needed)

Part 1: single-situation checks.
Part 2: a small 2D simulation. A car drives forward with fake depth from simple
obstacles and must get past them without touching, and must stop at a wall.
"""
import math
from avoid import Avoider, AvoidConfig

fails = 0


def check(cond, msg):
    global fails
    print(("ok:   " if cond else "FAIL: ") + msg)
    if not cond:
        fails += 1


def feed(a, l, c, r, secs, t0=0.0, dt=0.05):
    out = None
    t = t0
    while t < t0 + secs - 1e-9:
        out = a.update(l, c, r, t)
        t += dt
    return out, t


# ---------------- Part 1 ----------------
a = Avoider()
(s, th, why), t = feed(a, 10, 10, 10, 1.0)
check(s == 0 and th == a.cfg.cruise_pct, "clear path: straight at cruise (%s)" % why)

a = Avoider()
(s, th, why), t = feed(a, 3.0, 2.0, 10, 1.0)
check(s > 0 and th < a.cfg.cruise_pct, "obstacle ahead, right more open: steer right, slow down (%d, %d)" % (s, th))
a = Avoider()
(s, th, why), t = feed(a, 10, 2.0, 3.0, 1.0)
check(s < 0, "obstacle ahead, left more open: steer left (%d)" % s)

a = Avoider()
(s, th, why), t = feed(a, 5, 0.8, 5, 1.0)
check(th == 0 and why.startswith("STOP"), "center under 1.0 m: stop (%s)" % why)
(s, th, why), t = feed(a, 5, 1.2, 5, 1.0, t)
check(th == 0, "hysteresis: 1.2 m is not enough to move again")
(s, th, why), t = feed(a, 5, 1.6, 5, 1.0, t)
check(th > 0, "1.6 m: moves again (slowly, thr=%d)" % th)

a = Avoider()
(s, th, why), t = feed(a, None, None, None, 1.0)
check(th == 0 and "no depth" in why, "no depth data at all: stop")
a = Avoider()
(_, th1, _), t = feed(a, 10, 10, 10, 1.0)
(s, th, why), t = feed(a, 10, float("nan"), 10, 0.1, t)
check(th > 0, "one or two bad frames bridged (thr=%d)" % th)
(s, th, why), t = feed(a, 10, float("nan"), 10, 0.5, t)
check(th == 0, "bad center for > 0.3 s: stop (%s)" % why)

a = Avoider()
(s, th, why), t = feed(a, 0.5, 10, 10, 1.0)
check(s > 0, "wall close on the left: nudge right (%d, %s)" % (s, why))

a = Avoider()
(s, th, why), t = feed(a, 4.0, 2.0, 4.1, 1.0)
d1 = a.turn_dir
(s, th, why), t = feed(a, 4.1, 2.0, 4.0, 1.0, t)
check(a.turn_dir == d1, "left/right almost equal: keeps its first choice (no zig-zag)")

a = Avoider()
feed(a, 10, 10, 10, 1.0)
s, th, why = a.update(10, 1.5, 0.2, 1.05)
check(abs(s) <= a.cfg.steer_rate_pct_s * 0.05 + 1, "steering change limited per step (%d)" % s)

a = Avoider()
(s, th, why), t = feed(a, 0.5, 2.0, 0.5, 1.0)
check(abs(s) <= a.cfg.max_steer_pct and th >= 0, "never asks beyond max steer or for reverse")

# ---------------- Part 2: simulation ----------------
ZONES = [(15, 45), (-15, 15), (-45, -15)]  # degrees, left / center / right (left = positive)
MAX_RANGE = 10.0
CAR_R = 0.20          # donkey car "radius" for collision
SPEED_AT_100 = 4.0    # m/s at 100% throttle (rough guess, only for the sim)
WHEELBASE = 0.26
MAX_WHEEL_DEG = 25


def zone_depth(x, y, h, obstacles):
    out = []
    for lo, hi in ZONES:
        best = MAX_RANGE
        for deg in range(lo, hi + 1, 2):
            ang = h + math.radians(deg)
            dx, dy = math.cos(ang), math.sin(ang)
            for ox, oy, r in obstacles:          # ray vs circle
                fx, fy = x - ox, y - oy
                b = fx * dx + fy * dy
                cc = fx * fx + fy * fy - r * r
                disc = b * b - cc
                if disc >= 0:
                    tt = -b - math.sqrt(disc)
                    if tt > 0:
                        best = min(best, tt * math.cos(math.radians(deg)))  # depth = forward distance
        out.append(best)
    return out


def simulate(obstacles, secs=20.0, dt=0.05):
    a = Avoider()
    x = y = h = 0.0
    t = 0.0
    min_gap = 99.0
    stopped_at = None
    while t < secs:
        l, c, r = zone_depth(x, y, h, obstacles)
        steer, thr, _ = a.update(l, c, r, t)
        thr = min(thr, 15)                       # STM32 AUTO cap
        v = SPEED_AT_100 * thr / 100.0
        wheel = math.radians(MAX_WHEEL_DEG * steer / 100.0)
        # steer + = right = clockwise = heading decreases
        h -= v / WHEELBASE * math.tan(wheel) * dt
        x += v * math.cos(h) * dt
        y += v * math.sin(h) * dt
        for ox, oy, rr in obstacles:
            min_gap = min(min_gap, math.hypot(x - ox, y - oy) - rr - CAR_R)
        if thr == 0 and stopped_at is None and t > 1:
            stopped_at = x
        t += dt
    return x, y, min_gap, stopped_at


x, y, gap, _ = simulate([])
check(x > 4 and abs(y) < 0.1, "sim: empty field, drives straight (x=%.1f m, y=%.2f)" % (x, y))

x, y, gap, _ = simulate([(4.0, 0.15, 0.3)])
check(gap > 0 and x > 5, "sim: obstacle a bit left of center, gets past (x=%.1f, gap=%.2f m)" % (x, gap))

x, y, gap, _ = simulate([(4.0, -0.15, 0.3)])
check(gap > 0 and x > 5, "sim: obstacle a bit right of center, gets past (x=%.1f, gap=%.2f m)" % (x, gap))

x, y, gap, _ = simulate([(4.0, 0.0, 0.3)])
check(gap > 0 and x > 5, "sim: obstacle dead center, gets past (x=%.1f, gap=%.2f m)" % (x, gap))

x, y, gap, _ = simulate([(4.0, 0.0, 0.3), (7.0, 1.2, 0.3)])
check(gap > 0, "sim: two obstacles, no contact (gap=%.2f m)" % gap)

wall = [(4.0, yy / 10.0, 0.12) for yy in range(-40, 41, 2)]   # 8 m wall across the path
x, y, gap, _ = simulate(wall)
check(gap > 0, "sim: long wall across the path, turns and follows it, no contact (gap=%.2f m)" % gap)

# dead end: wall ahead plus walls on both sides, no way out -> must stop, not touch
box = [(4.0, yy / 10.0, 0.12) for yy in range(-8, 9, 2)]
box += [(xx / 10.0, 0.9, 0.12) for xx in range(10, 41, 2)]
box += [(xx / 10.0, -0.9, 0.12) for xx in range(10, 41, 2)]
x, y, gap, stopped = simulate(box)
check(gap > 0 and stopped is not None, "sim: dead end, stops without touching (stopped at x=%s, gap=%.2f m)" % (stopped and round(stopped, 2), gap))

print("\n%d FAILED" % fails if fails else "\nALL PASSED")
raise SystemExit(1 if fails else 0)
