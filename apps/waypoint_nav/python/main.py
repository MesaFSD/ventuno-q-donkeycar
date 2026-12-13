"""Waypoint_Nav_FSD: Linux side, SIMULATION ONLY for now (this app has no STM32 sketch yet).

Runs the waypoint follower against the simulated car in real time and prints status.
It never sends anything to the STM32. Driving the real car comes later, when:
  1. manual mode is finished in drive_fsd,
  2. a real PoseSource is chosen (nav/pose_source.py: MAVROS or MAVLink),
  3. the drive_fsd STM32 sketch is added to this app and send() below calls Bridge.call("auto_cmd", ...).

Runs the same way on a laptop:  cd apps/waypoint_nav/python && python3 main.py
"""
import math
import os
import time

from nav.config import NavConfig
from nav.geo import LocalFrame
from nav.mission import FOLLOWING, Mission
from nav.pose_source import SimPoseSource
from nav.waypoints import Path, load_csv

try:                                   # App Lab
    from arduino.app_utils import App
except ImportError:                    # laptop
    App = None

POSE_SOURCE = "sim"     # "sim" now. Later: "mavros" or "mavlink" (templates in nav/pose_source.py)
WAYPOINT_FILE = "example_loop.csv"
PRINT_EVERY_S = 0.5
RESTART_AFTER_S = 3.0   # sim: start the mission again this long after it ends

HERE = os.path.dirname(os.path.abspath(__file__))


def find_waypoints(name):
    for d in (os.path.join(HERE, "waypoints"), os.path.join(HERE, "..", "waypoints"), HERE):
        p = os.path.join(d, name)
        if os.path.exists(p):
            return p
    raise FileNotFoundError("waypoint file %s not found (put it in python/waypoints/ or ../waypoints/)" % name)


cfg = NavConfig()
wps = load_csv(find_waypoints(WAYPOINT_FILE))
frame = LocalFrame(wps[0].lat, wps[0].lon)       # origin = first waypoint
path = Path.from_waypoints(wps, frame, cfg.path_spacing_m)


def new_run():
    p0, p1 = path.pts[0], path.pts[1]
    src = SimPoseSource(cfg, p0[0], p0[1], math.atan2(p1[1] - p0[1], p1[0] - p0[0]))
    m = Mission(path, cfg)
    m.start()
    return src, m


if POSE_SOURCE != "sim":
    raise SystemExit("Only POSE_SOURCE = 'sim' is implemented in this template.")

src, mission = new_run()
t0 = time.monotonic()
state = {"last_print": 0.0, "last_t": None, "ended_at": None}
print("Waypoint_Nav_FSD (SIM): %d waypoints, path %.1f m, origin %.6f, %.6f" % (
    len(wps), path.length, frame.lat0, frame.lon0))


def send(cmd):
    """Real car later: Bridge.call("auto_cmd", cmd.steer_pct, cmd.thr_pct). Sim: nothing."""
    pass


def loop():
    global src, mission
    now = time.monotonic() - t0
    dt = 1.0 / cfg.loop_hz if state["last_t"] is None else now - state["last_t"]
    state["last_t"] = now

    pose = src.read(now)
    cmd = mission.update(pose, now)
    send(cmd)
    src.apply(cmd, dt)

    if mission.state != FOLLOWING:
        if state["ended_at"] is None:
            state["ended_at"] = now
            print("[%6.1f] mission %s: %s" % (now, mission.state, mission.reason))
        elif now - state["ended_at"] > RESTART_AFTER_S:
            src, mission = new_run()
            state["ended_at"] = None
            print("[%6.1f] restarting sim run" % now)

    if now - state["last_print"] >= PRINT_EVERY_S:
        state["last_print"] = now
        st = mission.status
        print("[%6.1f] %s x=%.2f y=%.2f v=%.2f | steer=%d thr=%d | s=%s/%s xt=%s v*=%s %s" % (
            now, mission.state, pose.x, pose.y, pose.speed, cmd.steer_pct, cmd.thr_pct,
            st.get("s"), st.get("length"), st.get("cross_track"), st.get("v_target"), cmd.reason))

    time.sleep(max(0.0, 1.0 / cfg.loop_hz - (time.monotonic() - t0 - now)))


if App is not None:
    App.run(user_loop=loop)
else:
    try:
        while True:
            loop()
    except KeyboardInterrupt:
        pass
