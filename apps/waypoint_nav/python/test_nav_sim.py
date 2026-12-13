"""Path following + obstacle avoidance together (uses drive_fsd/python/avoid.py).
Run: python3 test_nav_sim.py

Clearance numbers are from the car's reference point (rear axle center) to the obstacle surface.
The car is about 0.3 m wide, so a gap above 0.35 m leaves roughly 0.2 m of real clearance.
"""
from nav import sim
from nav.config import NavConfig
from nav.mission import FINISHED
from nav.waypoints import Path
from testutil import check, done

if sim.load_avoider() is None:
    print("drive_fsd/python/avoid.py not found: skipping (run from the repo)")
    done()

cfg = NavConfig(require_avoid=True)
line = Path([(0, 0), (25, 0)], [None, None], 0.25)

for oy in (0.0, 0.2, -0.2, 0.5, -0.5):
    r = sim.run(line, cfg, (0, 0, 0), obstacles=[(12.0, oy, 0.3)], duration_s=90)
    check(r["state"] == FINISHED and r["min_gap"] > 0.35,
          "obstacle on/near the path (offset %+.1f m): FINISHED, gap %.2f m" % (oy, r["min_gap"]))

# obstacle well off the path: no effect on tracking
r = sim.run(line, cfg, (0, 0, 0), obstacles=[(12.0, 3.0, 0.3)], duration_s=90)
check(r["state"] == FINISHED and r["max_cross_track"] < 0.1,
      "obstacle 3 m to the side: path unchanged (max cross-track %.2f m)" % r["max_cross_track"])

# wall across the path: must stop without touching, never reverse
wall = [(10.0, y / 10.0, 0.12) for y in range(-60, 61, 2)]
r = sim.run(line, cfg, (0, 0, 0), obstacles=wall, duration_s=40)
thr = [row[4] for row in r["trace"]]
check(r["min_gap"] > 0.3 and min(thr) >= 0, "wall across the path: no contact (gap %.2f m), never reverses" % r["min_gap"])
check(r["state"] != FINISHED, "wall across the path: does not claim FINISHED")

done()
