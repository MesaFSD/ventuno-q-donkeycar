"""Shared data types. See nav/__init__.py for frame and sign conventions."""
from dataclasses import dataclass
from typing import Optional


@dataclass
class Pose:
    x: float              # m, East of origin
    y: float              # m, North of origin
    yaw: float            # rad, ENU (0 = East, CCW positive)
    speed: float          # m/s, forward ground speed (>= 0 for this car)
    t: float              # s, time the pose was measured (monotonic clock)
    valid: bool = True    # False if the source says the estimate is not usable (e.g. EKF not healthy)
    source: str = ""      # "sim", "mavros", "mavlink", ...


@dataclass
class Command:
    steer_pct: int        # -100 left .. +100 right
    thr_pct: int          # 0 .. 100 forward, never negative
    reason: str = ""

    @staticmethod
    def stop(reason: str) -> "Command":
        return Command(0, 0, reason)


@dataclass
class Waypoint:
    lat: float                     # degrees
    lon: float                     # degrees
    speed: Optional[float] = None  # m/s target for the segment starting here (None = default)
