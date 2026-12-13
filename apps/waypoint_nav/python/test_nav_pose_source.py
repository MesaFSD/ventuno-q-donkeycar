"""Tests for nav/pose_source.py. Run: python3 test_nav_pose_source.py"""
import math

from nav.config import NavConfig
from nav.geo import LocalFrame
from nav.pose_source import (MavlinkPoseSource, MavrosPoseSource, SimPoseSource,
                             pose_from_global_position_int, pose_from_mavros)
from nav.types import Command
from testutil import check, done

LAT0, LON0 = 32.803600, -117.169300
f = LocalFrame(LAT0, LON0)

# GLOBAL_POSITION_INT: lat/lon degE7, vx North / vy East cm/s, hdg centidegrees
la, lo = f.to_latlon(3.0, 4.0)
p = pose_from_global_position_int(int(round(la * 1e7)), int(round(lo * 1e7)), 0, 150, 9000, f, 12.5)
check(abs(p.x - 3.0) < 0.02 and abs(p.y - 4.0) < 0.02, "GLOBAL_POSITION_INT position -> (%.3f, %.3f)" % (p.x, p.y))
check(abs(p.yaw) < 1e-9, "hdg 9000 cdeg (East) -> ENU yaw 0")
check(abs(p.speed - 1.5) < 1e-9 and p.t == 12.5 and p.valid, "speed 1.5 m/s from vx/vy, time kept, valid")
p = pose_from_global_position_int(int(la * 1e7), int(lo * 1e7), 100, 0, 0, f, 0)
check(abs(p.yaw - math.pi / 2) < 1e-9, "hdg 0 (North) -> ENU yaw pi/2")
p = pose_from_global_position_int(int(la * 1e7), int(lo * 1e7), 0, 0, 65535, f, 0)
check(not p.valid, "hdg 65535 (unknown) -> pose marked invalid")
p = pose_from_global_position_int(int(la * 1e7), int(lo * 1e7), 0, 0, 0, f, 0, ekf_ok=False)
check(not p.valid, "EKF not OK -> pose marked invalid")

# MAVROS: NavSatFix + compass_hdg (deg, 0 = North, CW) + ENU velocity
p = pose_from_mavros(la, lo, 180.0, 0.0, -2.0, f, 3.0)
check(abs(p.x - 3.0) < 0.02 and abs(p.y - 4.0) < 0.02, "MAVROS position")
check(abs(abs(p.yaw) - math.pi / 2) < 1e-9 and p.yaw < 0, "compass_hdg 180 (South) -> ENU yaw -pi/2")
check(abs(p.speed - 2.0) < 1e-9, "MAVROS speed from ENU velocity")

# templates are clearly not implemented yet
for cls, name in ((MavrosPoseSource, "MavrosPoseSource"), (MavlinkPoseSource, "MavlinkPoseSource")):
    try:
        cls(f)
        check(False, name + " raises NotImplementedError")
    except NotImplementedError:
        check(True, name + " raises NotImplementedError (template)")

# sim source: moves, and 'frozen' keeps returning the old timestamp
cfg = NavConfig()
s = SimPoseSource(cfg)
for i in range(40):
    s.apply(Command(0, 12, ""), 0.05)
p1 = s.read(2.0)
check(p1.x > 0.5 and abs(p1.y) < 1e-9, "sim car drives straight east (x=%.2f)" % p1.x)
s.frozen = True
s.apply(Command(0, 12, ""), 0.05)
p2 = s.read(3.0)
check(p2.t == 2.0 and p2.x == p1.x, "frozen source repeats the last pose (old time) so Mission can detect it")

done()
