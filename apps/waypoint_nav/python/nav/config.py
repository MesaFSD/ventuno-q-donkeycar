"""All tuning numbers in one place.

Values marked MEASURE are placeholders until they are measured on the donkey car.
Values marked TUNE are starting points to adjust after the first runs.
"""
from dataclasses import dataclass


@dataclass
class NavConfig:
    # ---- Vehicle (MEASURE) ----
    wheelbase_m: float = 0.32        # MEASURE: front axle to rear axle
    max_steer_deg: float = 25.0      # MEASURE: front wheel angle at steer_pct = 100
    steer_rate_pct_s: float = 400.0  # how fast steer_pct may change (servo + smoothness)

    # Throttle model: speed ~ (thr_pct - thr_deadband_pct) / thr_pct_per_mps   (MEASURE both)
    thr_deadband_pct: float = 6.0    # MEASURE: lowest throttle % where the car starts rolling
    thr_pct_per_mps: float = 6.0     # MEASURE: extra throttle % per 1 m/s of speed

    # ---- Limits (match the STM32) ----
    auto_fwd_cap_pct: int = 15       # STM32 AUTO_FWD_CAP_PCT. Never ask for more than this.
    min_move_pct: int = 7            # lowest throttle that still moves the car (avoid.py uses 7 too)

    # ---- Pure pursuit (TUNE) ----
    lookahead_min_m: float = 1.0     # lookahead at low speed
    lookahead_max_m: float = 4.0
    lookahead_time_s: float = 1.2    # lookahead = speed * this, clamped to min..max
    max_steer_pct: int = 100         # hardest turn pure pursuit may ask for

    # ---- Speed (TUNE) ----
    cruise_mps: float = 1.0          # default target speed when a waypoint has no speed
    max_mps: float = 1.5             # never target more than this
    max_lat_accel: float = 1.0       # m/s^2, slows down in tight turns: v <= sqrt(a / |curvature|)
    decel_mps2: float = 0.8          # used for the slow-down before the last waypoint
    curvature_preview_m: float = 3.0 # look this far ahead for curves when picking speed
    speed_kp: float = 4.0            # throttle % per (m/s of speed error)
    speed_ki: float = 2.0            # throttle % per (m/s * s)
    speed_i_limit_pct: float = 4.0   # integral term clamp

    # ---- Path handling ----
    path_spacing_m: float = 0.25     # waypoints are filled in to this spacing
    search_window_m: float = 5.0     # nearest-point search only looks this far ahead (no jumps on loops)
    arrive_radius_m: float = 1.0     # within this of the last point (and past it) = finished

    # ---- Safety (aborts are latched: mission stops and must be restarted) ----
    pose_stale_s: float = 0.3        # no fresh valid pose for this long -> stop
    max_cross_track_m: float = 2.0   # farther than this from the path -> abort
    geofence_radius_m: float = 60.0  # farther than this from the origin -> abort (0 = off)
    require_avoid: bool = False      # True = no obstacle data -> stop (turn on once the camera is in)

    # ---- Path + avoidance blending (TUNE) ----
    side_guard_m: float = 1.2        # path steering may not turn toward a side closer than this
    rejoin_hold_m: float = 1.5       # after avoiding, travel this far before turning back toward
                                     # the obstacle's side (the camera can't see beside the car)

    # ---- Loop ----
    loop_hz: float = 20.0            # same rate drive_fsd sends auto_cmd
