"""Pure pursuit steering (Coulter, CMU-RI-TR-92-01, 1992), adaptive lookahead.

1. Find the closest point on the path (forward-only search, so loops can't make it jump back).
2. Go `Ld` meters further along the path: that is the goal point. Ld = speed * lookahead_time,
   clamped to [lookahead_min_m, lookahead_max_m].
3. In the car frame (rear axle), with alpha = angle to the goal point:
       curvature k = 2 sin(alpha) / Ld          (k > 0 = turn left)
       wheel angle delta = atan(wheelbase * k)
4. Convert to steer_pct (+right) and clamp.
"""
import math

from .config import NavConfig
from .geo import wrap_pi
from .types import Pose
from .vehicle_model import angle_to_steer_pct
from .waypoints import Path


class PurePursuit:
    def __init__(self, cfg: NavConfig):
        self.cfg = cfg
        self.idx = 0          # last nearest segment (search starts here)
        self.info = {}

    def reset(self):
        self.idx = 0
        self.info = {}

    def lookahead(self, speed):
        c = self.cfg
        return max(c.lookahead_min_m, min(c.lookahead_max_m, speed * c.lookahead_time_s))

    def steer(self, pose: Pose, path: Path):
        c = self.cfg
        i, dist, s_near = path.nearest(pose.x, pose.y, self.idx, c.search_window_m)
        self.idx = i
        Ld = self.lookahead(pose.speed)
        gx, gy = path.point_at_s(s_near + Ld, i)
        # if the goal point is the path end and closer than Ld, use the real distance
        dx, dy = gx - pose.x, gy - pose.y
        d_goal = math.hypot(dx, dy)
        if d_goal < 1e-6:
            k = 0.0
            alpha = 0.0
        else:
            alpha = wrap_pi(math.atan2(dy, dx) - pose.yaw)
            k = 2.0 * math.sin(alpha) / max(d_goal, 1e-3)
        delta = math.atan(c.wheelbase_m * k)
        pct = angle_to_steer_pct(delta, c)
        pct = max(-c.max_steer_pct, min(c.max_steer_pct, pct))
        self.info = dict(idx=i, s=s_near, dist_to_path=dist, lookahead=Ld, goal=(gx, gy),
                         alpha=alpha, curvature=k, cross_track=path.cross_track(pose.x, pose.y, i))
        return pct
