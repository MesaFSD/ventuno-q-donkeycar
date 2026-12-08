"""Obstacle avoidance: nearest distance on the left, center and right -> steering and throttle.

Input:  three distances in meters (nearest obstacle in each zone), or None/0/NaN if unknown.
Output: (steer_pct, thr_pct, reason). steer: -100 full left .. +100 full right.
        thr: 0..100 forward (this never asks for reverse).

Safe defaults: unknown center distance, or no fresh depth data -> stop.
The STM32 still has the final say (caps, timeout, radio override).
All tuning numbers are in AvoidConfig. CHECK FRIDAY: STOP_M vs. the camera's minimum range.
"""
import math
from dataclasses import dataclass


@dataclass
class AvoidConfig:
    stop_m: float = 1.0        # center closer than this -> stop
    resume_m: float = 1.3      # after a stop, center must be farther than this to move again
    slow_m: float = 3.0        # start slowing down when center is closer than this
    avoid_m: float = 2.5       # start steering away when center is closer than this
    side_m: float = 0.8        # a side closer than this pushes steering the other way
    cruise_pct: int = 12       # throttle when the path is clear (STM32 caps AUTO at 15)
    min_move_pct: int = 7      # lowest throttle that still moves the car  CHECK FRIDAY
    max_steer_pct: int = 80    # hardest turn the avoider asks for
    side_push_pct: int = 30    # steering added when one side is too close
    tie_m: float = 0.3         # left/right closer than this = "same", keep the last choice
    steer_rate_pct_s: float = 400.0  # steering can change at most this much per second
    smooth: float = 0.5        # 0..1, how much each new reading counts (1 = no smoothing)
    stale_s: float = 0.3       # no valid reading for this long -> stop


def _valid(d):
    return d is not None and not (isinstance(d, float) and math.isnan(d)) and d > 0


class Avoider:
    def __init__(self, cfg: AvoidConfig = None):
        self.cfg = cfg or AvoidConfig()
        self.f = [None, None, None]      # smoothed left, center, right
        self.last_valid_t = None
        self.stopped = True              # start stopped; must see a clear path first
        self.turn_dir = 0                # -1 left, +1 right, 0 none (committed avoid direction)
        self.steer = 0.0
        self.last_t = None

    def _smooth(self, i, d):
        if not _valid(d):
            return
        a = self.cfg.smooth
        self.f[i] = d if self.f[i] is None else a * d + (1 - a) * self.f[i]

    def _rate_limit(self, target, now):
        dt = 0.05 if self.last_t is None else max(0.0, now - self.last_t)
        step = self.cfg.steer_rate_pct_s * dt
        self.steer += max(-step, min(step, target - self.steer))
        return self.steer

    def update(self, left, center, right, now):
        c = self.cfg
        if _valid(center):
            self.last_valid_t = now
        for i, d in enumerate((left, center, right)):
            self._smooth(i, d)

        # 1. no valid center reading for stale_s -> stop (unknown is treated as blocked).
        #    A single bad frame is bridged with the last smoothed value.
        if self.last_valid_t is None or now - self.last_valid_t > c.stale_s or self.f[1] is None:
            self.stopped = True
            self.f = [None, None, None]
            self.last_t = now
            self.steer = 0.0
            return 0, 0, "STOP: no depth"

        L = self.f[0] if self.f[0] is not None else c.side_m   # unknown side: assume close
        C = self.f[1]
        R = self.f[2] if self.f[2] is not None else c.side_m

        # 2. stop / resume with hysteresis
        if C < c.stop_m:
            self.stopped = True
        elif self.stopped and C > c.resume_m:
            self.stopped = False
        if self.stopped:
            self.last_t = now
            self.steer = 0.0
            return 0, 0, "STOP: obstacle %.2f m" % C

        # 3. speed: full cruise when clear, slower as the obstacle gets closer
        k = (C - c.stop_m) / (c.slow_m - c.stop_m)
        k = max(0.0, min(1.0, k))
        thr = max(c.min_move_pct, round(c.cruise_pct * k))

        # 4. steering
        target = 0.0
        reason = "CLEAR"
        if C < c.avoid_m:
            if abs(R - L) > c.tie_m:
                self.turn_dir = 1 if R > L else -1     # clearly more room on one side
            elif self.turn_dir == 0:
                self.turn_dir = 1 if R >= L else -1    # a tie: pick once, then stick with it
            urgency = (c.avoid_m - C) / (c.avoid_m - c.stop_m)
            urgency = max(0.4, min(1.0, urgency))
            target = self.turn_dir * c.max_steer_pct * urgency
            reason = "AVOID %s" % ("RIGHT" if self.turn_dir > 0 else "LEFT")
        elif C > c.avoid_m + 0.3:
            self.turn_dir = 0
        if L < c.side_m:
            target += c.side_push_pct
            reason += " +wall left"
        if R < c.side_m:
            target -= c.side_push_pct
            reason += " +wall right"
        target = max(-c.max_steer_pct, min(c.max_steer_pct, target))

        steer = self._rate_limit(target, now)
        self.last_t = now
        return int(round(steer)), int(thr), reason
