"""Kinematic bicycle model of the donkey car, for simulation only.

Reference point = rear axle center (what pure pursuit assumes).
    x'   = v cos(yaw)
    y'   = v sin(yaw)
    yaw' = v / L * tan(delta)          delta > 0 = wheels turned LEFT (CCW)
steer_pct is +right, so delta = -steer_pct / 100 * max_steer.
Speed follows the throttle model in NavConfig with a first-order lag.
Good enough for low-speed path tracking; it ignores tire slip.
"""
import math

from .config import NavConfig
from .geo import wrap_pi


def steer_pct_to_angle(steer_pct, cfg: NavConfig):
    return -max(-100.0, min(100.0, steer_pct)) / 100.0 * math.radians(cfg.max_steer_deg)


def angle_to_steer_pct(delta_rad, cfg: NavConfig):
    return -delta_rad / math.radians(cfg.max_steer_deg) * 100.0


def thr_pct_to_speed(thr_pct, cfg: NavConfig):
    return max(0.0, (thr_pct - cfg.thr_deadband_pct) / cfg.thr_pct_per_mps)


def speed_to_thr_pct(speed_mps, cfg: NavConfig):
    return 0.0 if speed_mps <= 0 else cfg.thr_deadband_pct + speed_mps * cfg.thr_pct_per_mps


class BicycleModel:
    def __init__(self, cfg: NavConfig, x=0.0, y=0.0, yaw=0.0, speed=0.0,
                 speed_tau_s=0.4, steer_rate_pct_s=300.0):
        self.cfg = cfg
        self.x, self.y, self.yaw, self.speed = x, y, yaw, speed
        self.steer_pct = 0.0                 # actual (lags the command like a real servo)
        self.speed_tau_s = speed_tau_s
        self.steer_rate_pct_s = steer_rate_pct_s

    def step(self, steer_cmd_pct, thr_cmd_pct, dt):
        # servo: rate-limited toward the command
        step = self.steer_rate_pct_s * dt
        self.steer_pct += max(-step, min(step, steer_cmd_pct - self.steer_pct))
        # motor: first-order lag toward the speed this throttle gives
        target = thr_pct_to_speed(max(0.0, thr_cmd_pct), self.cfg)
        self.speed += (target - self.speed) * min(1.0, dt / self.speed_tau_s)
        delta = steer_pct_to_angle(self.steer_pct, self.cfg)
        self.x += self.speed * math.cos(self.yaw) * dt
        self.y += self.speed * math.sin(self.yaw) * dt
        self.yaw = wrap_pi(self.yaw + self.speed / self.cfg.wheelbase_m * math.tan(delta) * dt)
