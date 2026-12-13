"""Target speed along the path, and a speed controller that outputs throttle %.

Target speed = the smallest of:
  - the waypoint's own speed (or cruise_mps), capped at max_mps
  - sqrt(max_lat_accel / |curvature|) for the sharpest curve within curvature_preview_m ahead
  - sqrt(2 * decel * distance_left) so it rolls to a stop at the last waypoint
Throttle = feed-forward from the throttle model + PI on speed error.
Never negative (no reverse), never above auto_fwd_cap_pct. Below min_move_pct it sends 0
unless the target really wants motion (then min_move_pct), so it never sits buzzing.
"""
import math

from .config import NavConfig
from .vehicle_model import speed_to_thr_pct
from .waypoints import Path


def target_speed(path: Path, s, cfg: NavConfig):
    v = path.speed_at_s(s)
    v = cfg.cruise_mps if v is None else v
    v = min(v, cfg.max_mps)
    # curves ahead
    kmax = 0.0
    step = cfg.path_spacing_m * 2
    t = s
    while t <= min(path.length, s + cfg.curvature_preview_m):
        kmax = max(kmax, abs(path.curvature_at_s(t)))
        t += step
    if kmax > 1e-6:
        v = min(v, math.sqrt(cfg.max_lat_accel / kmax))
    # stop at the end
    left = max(0.0, path.length - s)
    v = min(v, math.sqrt(2.0 * cfg.decel_mps2 * left))
    return v


class SpeedController:
    def __init__(self, cfg: NavConfig):
        self.cfg = cfg
        self.i_term = 0.0

    def reset(self):
        self.i_term = 0.0

    def throttle(self, v_target, v_now, dt):
        c = self.cfg
        if v_target <= 0.05:
            self.i_term = 0.0
            return 0
        err = v_target - v_now
        self.i_term = max(-c.speed_i_limit_pct, min(c.speed_i_limit_pct, self.i_term + c.speed_ki * err * dt))
        thr = speed_to_thr_pct(v_target, c) + c.speed_kp * err + self.i_term
        thr = max(0.0, min(float(c.auto_fwd_cap_pct), thr))
        if thr < c.min_move_pct:
            thr = c.min_move_pct
        return int(round(thr))
