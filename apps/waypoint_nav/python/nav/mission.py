"""Mission state machine: turns poses (+ optional obstacle data) into Commands.

States:
  IDLE       not started                          -> always STOP
  FOLLOWING  driving the path
  FINISHED   reached the last waypoint            -> STOP (latched)
  ABORTED    a safety check failed                -> STOP (latched until reset())

Abort checks (every update while FOLLOWING):
  - no valid pose, or pose older than pose_stale_s
  - farther than max_cross_track_m from the path
  - outside geofence_radius_m from the origin (0 = off)
A stale pose that comes back fresh does NOT un-abort: a person restarts the mission.
"""
import math

from .arbiter import arbitrate
from .config import NavConfig
from .pure_pursuit import PurePursuit
from .speed import SpeedController, target_speed
from .types import Command, Pose
from .waypoints import Path

IDLE, FOLLOWING, FINISHED, ABORTED = "IDLE", "FOLLOWING", "FINISHED", "ABORTED"


class Mission:
    def __init__(self, path: Path, cfg: NavConfig = None):
        self.path = path
        self.cfg = cfg or NavConfig()
        self.pp = PurePursuit(self.cfg)
        self.sc = SpeedController(self.cfg)
        self.state = IDLE
        self.reason = "not started"
        self.last_t = None
        self.steer = 0.0
        self.status = {}
        self.hold_dir = 0          # +1 avoided right, -1 avoided left (see arbiter)
        self.hold_until_s = 0.0

    def start(self):
        self.pp.reset()
        self.sc.reset()
        self.state = FOLLOWING
        self.reason = "started"
        self.last_t = None
        self.steer = 0.0
        self.hold_dir = 0
        self.hold_until_s = 0.0

    def reset(self):
        self.state = IDLE
        self.reason = "reset"

    def _abort(self, why):
        self.state = ABORTED
        self.reason = why
        return Command.stop("ABORT: " + why)

    def update(self, pose: Pose, now: float, avoid=None, zones=None) -> Command:
        """avoid = Avoider.update() output or None; zones = (left, center, right) m or None."""
        c = self.cfg
        if self.state != FOLLOWING:
            return Command.stop("%s: %s" % (self.state, self.reason))

        # ---- safety checks ----
        if pose is None or not pose.valid:
            return self._abort("no valid pose")
        if now - pose.t > c.pose_stale_s:
            return self._abort("pose stale (%.2f s old)" % (now - pose.t))
        if c.geofence_radius_m > 0 and math.hypot(pose.x, pose.y) > c.geofence_radius_m:
            return self._abort("outside geofence (%.1f m from origin)" % math.hypot(pose.x, pose.y))

        steer_target = self.pp.steer(pose, self.path)
        info = self.pp.info
        if info["dist_to_path"] > c.max_cross_track_m:
            return self._abort("off path (%.2f m)" % info["dist_to_path"])

        # ---- finished? ----
        ex, ey = self.path.pts[-1]
        d_end = math.hypot(pose.x - ex, pose.y - ey)
        left = self.path.length - info["s"]
        if d_end < c.arrive_radius_m and left < c.arrive_radius_m:
            self.state = FINISHED
            self.reason = "reached last waypoint"
            return Command.stop("FINISHED")

        # ---- steering (rate limited) and speed ----
        dt = 1.0 / c.loop_hz if self.last_t is None else max(1e-3, now - self.last_t)
        self.last_t = now
        step = c.steer_rate_pct_s * dt
        self.steer += max(-step, min(step, steer_target - self.steer))
        v_t = target_speed(self.path, info["s"], c)
        thr = self.sc.throttle(v_t, pose.speed, dt)

        # remember which way we avoided, and keep that side blocked for rejoin_hold_m of travel
        if avoid is not None and avoid[2].startswith("AVOID"):
            self.hold_dir = 1 if "RIGHT" in avoid[2] else -1
            self.hold_until_s = info["s"] + c.rejoin_hold_m
        elif self.hold_dir and info["s"] >= self.hold_until_s:
            self.hold_dir = 0

        path_cmd = Command(int(round(self.steer)), thr, "PATH")
        cmd = arbitrate(path_cmd, avoid, c.require_avoid, zones, c.side_guard_m, self.hold_dir)
        if cmd.steer_pct != path_cmd.steer_pct:
            self.steer = float(cmd.steer_pct)   # keep the rate limiter in step with what was sent
        self.status = dict(state=self.state, s=round(info["s"], 2), length=round(self.path.length, 2),
                           cross_track=round(info["cross_track"], 3), lookahead=round(info["lookahead"], 2),
                           v_target=round(v_t, 2), dist_to_end=round(d_end, 2), reason=cmd.reason)
        return cmd
