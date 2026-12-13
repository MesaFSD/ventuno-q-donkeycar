"""Closed-loop simulation: Mission + simulated car (+ optional obstacles and avoidance).

Run from apps/waypoint_nav/python:
    python3 -m nav.sim                          # built-in example loop
    python3 -m nav.sim waypoints/example_loop.csv --plot run.png
    python3 -m nav.sim --obstacle 10,0,0.3 --plot obs.png

Obstacle avoidance uses drive_fsd's avoid.py (found through the repo layout) with fake depth
made by ray casting against circular obstacles, like drive_fsd/python/test_avoid.py.
"""
import argparse
import math
import os
import sys

from .config import NavConfig
from .geo import LocalFrame
from .mission import FINISHED, Mission
from .pose_source import SimPoseSource
from .types import Waypoint
from .waypoints import Path, load_csv

# camera model for fake depth (OAK-D-LR is wide; matches drive_fsd's left/center/right thirds)
FOV_DEG = 80.0
MAX_RANGE_M = 10.0


def load_avoider():
    """drive_fsd's Avoider, if the repo layout is there. None if not found."""
    here = os.path.dirname(os.path.abspath(__file__))
    cand = os.path.normpath(os.path.join(here, "..", "..", "..", "drive_fsd", "python"))
    if os.path.exists(os.path.join(cand, "avoid.py")) and cand not in sys.path:
        sys.path.insert(0, cand)
    try:
        from avoid import Avoider  # noqa
        return Avoider
    except ImportError:
        return None


def _ray_circle(px, py, ang, cx, cy, r):
    dx, dy = math.cos(ang), math.sin(ang)
    fx, fy = px - cx, py - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t > 0 else None


def fake_zones(x, y, yaw, obstacles, rays_per_zone=9):
    """Nearest hit in left / center / right thirds of the FOV. None = nothing seen (clear).
    Clear is reported as MAX_RANGE_M so the avoider treats it as open space."""
    half = math.radians(FOV_DEG) / 2
    zones = []
    for z in range(3):                       # 0 = left, 1 = center, 2 = right
        best = MAX_RANGE_M
        for k in range(rays_per_zone):
            frac = (z + (k + 0.5) / rays_per_zone) / 3.0
            ang = yaw + half - frac * 2 * half   # left edge first (CCW = left)
            for (cx, cy, r) in obstacles:
                d = _ray_circle(x, y, ang, cx, cy, r)
                if d is not None and d < best:
                    best = d
        zones.append(best)
    return zones


def run(path: Path, cfg: NavConfig = None, start=(0.0, 0.0, 0.0), obstacles=(), duration_s=120.0,
        pos_noise_m=0.0, freeze_pose_at_s=None):
    """Returns a dict: trace [(t, x, y, steer, thr, reason)], state, max_cross_track, min_gap, ..."""
    cfg = cfg or NavConfig()
    m = Mission(path, cfg)
    src = SimPoseSource(cfg, *start, pos_noise_m=pos_noise_m)
    Avoider = load_avoider() if obstacles else None
    avoider = Avoider() if Avoider else None
    if obstacles and avoider is None:
        raise RuntimeError("obstacles given but drive_fsd/python/avoid.py was not found")
    m.start()
    dt = 1.0 / cfg.loop_hz
    t = 0.0
    trace = []
    max_xt = 0.0
    min_gap = float("inf")
    while t < duration_s:
        if freeze_pose_at_s is not None and t >= freeze_pose_at_s:
            src.frozen = True
        pose = src.read(t)
        avoid = zones = None
        if avoider is not None:
            zones = fake_zones(src.car.x, src.car.y, src.car.yaw, obstacles)
            avoid = avoider.update(*zones, t)
        cmd = m.update(pose, t, avoid, zones)
        if m.status and m.state == "FOLLOWING":
            max_xt = max(max_xt, abs(m.status["cross_track"]))
        for (cx, cy, r) in obstacles:
            min_gap = min(min_gap, math.hypot(src.car.x - cx, src.car.y - cy) - r)
        trace.append((round(t, 3), src.car.x, src.car.y, cmd.steer_pct, cmd.thr_pct, cmd.reason))
        if m.state != "FOLLOWING" and src.car.speed < 0.02:
            break
        src.apply(cmd, dt)
        t += dt
    end = src.car
    ex, ey = path.pts[-1]
    return dict(trace=trace, state=m.state, reason=m.reason, max_cross_track=max_xt, min_gap=min_gap,
                time_s=t, end_xy=(end.x, end.y), end_error=math.hypot(end.x - ex, end.y - ey))


def example_path(cfg: NavConfig = None):
    """A 20 m x 10 m rounded loop built from waypoints near Mesa College (made-up spot)."""
    cfg = cfg or NavConfig()
    lat0, lon0 = 32.803600, -117.169300
    frame = LocalFrame(lat0, lon0)
    xy = []
    for i in range(0, 361, 15):           # stadium shape
        a = math.radians(i)
        xy.append((10.0 * math.sin(a), 5.0 - 5.0 * math.cos(a)))
    wps = [Waypoint(*frame.to_latlon(x, y)) for (x, y) in xy]
    return Path.from_waypoints(wps, frame, cfg.path_spacing_m), frame


def plot(path: Path, result, out_png, obstacles=()):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed: skipping plot")
        return False
    fig, ax = plt.subplots(figsize=(7, 6))
    ax.plot([p[0] for p in path.pts], [p[1] for p in path.pts], "--", color="#888", label="path")
    ax.plot([r[1] for r in result["trace"]], [r[2] for r in result["trace"]], color="#00BFB4", label="car")
    for (cx, cy, r) in obstacles:
        ax.add_patch(plt.Circle((cx, cy), r, color="#e5484d"))
    ax.set_aspect("equal", adjustable="box")
    ys = [p[1] for p in path.pts] + [r[2] for r in result["trace"]]
    mid = (max(ys) + min(ys)) / 2
    half = max(3.0, (max(ys) - min(ys)) / 2 + 1.0)
    ax.set_ylim(mid - half, mid + half)
    ax.grid(alpha=0.3)
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_title("%s, max cross-track %.2f m" % (result["state"], result["max_cross_track"]))
    ax.legend(loc="lower right")
    fig.savefig(out_png, dpi=110, bbox_inches="tight")
    plt.close(fig)
    return True


def main(argv=None):
    ap = argparse.ArgumentParser(description="Waypoint follower simulation")
    ap.add_argument("csv", nargs="?", help="waypoint CSV (lat,lon,speed). Default: built-in loop")
    ap.add_argument("--plot", help="save a PNG of the run")
    ap.add_argument("--obstacle", action="append", default=[], help="x,y,r in meters (repeatable)")
    ap.add_argument("--noise", type=float, default=0.0, help="GPS position noise, m (1 sigma)")
    a = ap.parse_args(argv)
    cfg = NavConfig()
    if a.csv:
        wps = load_csv(a.csv)
        frame = LocalFrame(wps[0].lat, wps[0].lon)
        path = Path.from_waypoints(wps, frame, cfg.path_spacing_m)
    else:
        path, frame = example_path(cfg)
    obstacles = [tuple(float(v) for v in o.split(",")) for o in a.obstacle]
    p0, p1 = path.pts[0], path.pts[1]
    start = (p0[0], p0[1], math.atan2(p1[1] - p0[1], p1[0] - p0[0]))
    if obstacles:
        cfg.require_avoid = True
    res = run(path, cfg, start, obstacles, pos_noise_m=a.noise)
    print("state=%s (%s)  time=%.1f s  path=%.1f m  max cross-track=%.2f m  end error=%.2f m%s" % (
        res["state"], res["reason"], res["time_s"], path.length, res["max_cross_track"], res["end_error"],
        "  min gap=%.2f m" % res["min_gap"] if obstacles else ""))
    if a.plot:
        if plot(path, res, a.plot, obstacles):
            print("plot saved:", a.plot)
    return 0 if res["state"] == FINISHED else 1


if __name__ == "__main__":
    raise SystemExit(main())
