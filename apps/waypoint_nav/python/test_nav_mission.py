"""Tests for nav/mission.py (state machine + safety aborts). Run: python3 test_nav_mission.py"""
import math

from nav import sim
from nav.config import NavConfig
from nav.mission import ABORTED, FINISHED, FOLLOWING, IDLE, Mission
from nav.types import Pose
from nav.waypoints import Path
from testutil import check, done

cfg = NavConfig()
line = Path([(0, 0), (30, 0)], [None, None], 0.25)

# not started -> always stop
m = Mission(line, cfg)
c = m.update(Pose(0, 0, 0, 0, 0), 0)
check(m.state == IDLE and c.thr_pct == 0, "IDLE: commands are STOP")

# full run on the example loop
path, frame = sim.example_path(cfg)
p0, p1 = path.pts[0], path.pts[1]
start = (p0[0], p0[1], math.atan2(p1[1] - p0[1], p1[0] - p0[0]))
r = sim.run(path, cfg, start)
check(r["state"] == FINISHED, "example loop: FINISHED (%s)" % r["reason"])
check(r["max_cross_track"] < 0.3, "example loop: max cross-track %.2f m (< 0.3)" % r["max_cross_track"])
check(r["end_error"] < cfg.arrive_radius_m, "stopped within the arrive radius (%.2f m)" % r["end_error"])
thr = [row[4] for row in r["trace"]]
st = [row[3] for row in r["trace"]]
check(min(thr) >= 0 and max(thr) <= cfg.auto_fwd_cap_pct, "throttle stayed 0..%d (never reverse)" % cfg.auto_fwd_cap_pct)
check(min(st) >= -100 and max(st) <= 100, "steering stayed within -100..100")

# with GPS-like noise (5 cm) it still finishes
r = sim.run(path, cfg, start, pos_noise_m=0.05)
check(r["state"] == FINISHED and r["max_cross_track"] < 0.4,
      "5 cm GPS noise: FINISHED, max cross-track %.2f m" % r["max_cross_track"])

# pose stops updating (dead GPS/EKF) -> abort, latched, stops
r = sim.run(line, cfg, (0, 0, 0), freeze_pose_at_s=5.0)
check(r["state"] == ABORTED and "stale" in r["reason"], "pose freezes -> ABORTED (%s)" % r["reason"])
check(r["trace"][-1][4] == 0, "after abort the throttle is 0")

# invalid pose -> abort
m = Mission(line, cfg)
m.start()
c = m.update(Pose(0, 0, 0, 0, 0.0, valid=False), 0.0)
check(m.state == ABORTED and c.thr_pct == 0, "invalid pose (EKF not healthy) -> ABORTED")
c = m.update(Pose(0, 0, 0, 0, 1.0), 1.0)
check(m.state == ABORTED and c.thr_pct == 0, "abort is latched: a good pose does not restart it")
m.start()
check(m.state == FOLLOWING, "start() after an abort runs again (a person decides)")

# too far from the path -> abort
m = Mission(line, cfg)
m.start()
m.update(Pose(5, cfg.max_cross_track_m + 0.5, 0, 0, 0), 0)
check(m.state == ABORTED and "off path" in m.reason, "farther than max_cross_track_m -> ABORTED")

# geofence
m = Mission(Path([(0, 0), (100, 0)], [None, None], 0.25), cfg)
m.start()
m.update(Pose(cfg.geofence_radius_m + 1, 0, 0, 0, 0), 0)
check(m.state == ABORTED and "geofence" in m.reason, "outside the geofence -> ABORTED")

# require_avoid without data: stops but does not abort (resumes when data comes back)
cfg2 = NavConfig(require_avoid=True)
m = Mission(line, cfg2)
m.start()
c = m.update(Pose(0, 0, 0, 0, 0), 0)
check(c.thr_pct == 0 and m.state == FOLLOWING, "require_avoid, no obstacle data -> STOP but still FOLLOWING")
c = m.update(Pose(0.1, 0, 0, 0, 0.05), 0.05, avoid=(0, 12, "CLEAR"))
check(c.thr_pct > 0, "obstacle data back and clear -> moves again")

done()
