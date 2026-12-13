"""Tests for nav/pure_pursuit.py with the bicycle model in closed loop. Run: python3 test_nav_pure_pursuit.py"""
import math

from nav.config import NavConfig
from nav.pure_pursuit import PurePursuit
from nav.types import Pose
from nav.vehicle_model import BicycleModel
from nav.waypoints import Path
from testutil import check, done

cfg = NavConfig()


def drive(path, x, y, yaw, thr=12, secs=40.0, settle_s=0.0):
    """Closed loop at constant throttle. Returns max |cross-track| after settle_s, and final s."""
    car = BicycleModel(cfg, x, y, yaw)
    pp = PurePursuit(cfg)
    dt = 1.0 / cfg.loop_hz
    t, worst, s = 0.0, 0.0, 0.0
    while t < secs:
        steer = pp.steer(Pose(car.x, car.y, car.yaw, car.speed, t), path)
        s = pp.info["s"]
        if t >= settle_s:
            worst = max(worst, abs(pp.info["cross_track"]))
        if s > path.length - 2.0:
            break
        car.step(steer, thr, dt)
        t += dt
    return worst, s


# steering sign: car LEFT of an eastbound path must steer RIGHT (+)
p = Path([(0, 0), (30, 0)], [None, None], 0.25)
pp = PurePursuit(cfg)
check(pp.steer(Pose(2, 1.0, 0.0, 1.0, 0), p) > 0, "car left of path -> steer right (+)")
check(pp.steer(Pose(2, -1.0, 0.0, 1.0, 0), p) < 0, "car right of path -> steer left (-)")
check(abs(pp.steer(Pose(2, 0.0, 0.0, 1.0, 0), p)) < 1e-6, "on the path, pointing along it -> steer 0")

# lookahead clamps
check(pp.lookahead(0.0) == cfg.lookahead_min_m, "lookahead at 0 m/s = min")
check(pp.lookahead(100.0) == cfg.lookahead_max_m, "lookahead at high speed = max")

# straight line, start 1 m off: converges
worst, _ = drive(p, 0.0, 1.0, 0.0, settle_s=10.0)
check(worst < 0.10, "straight line from 1 m off: settles within 10 cm after 10 s (worst %.3f m)" % worst)

# circle R = 4 m (sharp for this car): stays close
R = 4.0
xy = [(R * math.sin(math.radians(a)), R - R * math.cos(math.radians(a))) for a in range(0, 331, 10)]
c = Path(xy, [None] * len(xy), 0.25)
worst, s = drive(c, 0.0, 0.0, 0.0, thr=11, settle_s=3.0)
check(worst < 0.35, "circle R=4 m: worst cross-track %.3f m (< 0.35)" % worst)

# S-curve (sine, amplitude 2 m, wavelength 16 m)
xy = [(x * 0.5, 2.0 * math.sin(2 * math.pi * x * 0.5 / 16.0)) for x in range(0, 81)]
sc = Path(xy, [None] * len(xy), 0.25)
yaw0 = math.atan2(xy[1][1] - xy[0][1], xy[1][0] - xy[0][0])
worst, s = drive(sc, 0.0, 0.0, yaw0, secs=70.0, settle_s=2.0)
check(worst < 0.30 and s > sc.length - 3, "S-curve: worst cross-track %.3f m (< 0.30), reached the end" % worst)

# steering output always in range
pp = PurePursuit(cfg)
vals = [pp.steer(Pose(5, 0, math.radians(a), 1.0, 0), p) for a in range(-180, 181, 15)]
check(all(-100 <= v <= 100 for v in vals), "steer_pct always within -100..100 even facing backwards")

done()
