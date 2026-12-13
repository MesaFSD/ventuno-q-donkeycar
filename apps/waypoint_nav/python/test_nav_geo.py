"""Tests for nav/geo.py. Run: python3 test_nav_geo.py"""
import math

from nav.geo import LocalFrame, enu_yaw_to_ned, haversine_m, ned_yaw_to_enu, wrap_pi
from testutil import check, done

LAT0, LON0 = 32.803600, -117.169300
f = LocalFrame(LAT0, LON0)

x, y = f.to_xy(LAT0, LON0)
check(abs(x) < 1e-6 and abs(y) < 1e-6, "origin maps to (0, 0)")

# 0.001 deg north / east: compare with great-circle distance (sphere vs ellipsoid differ < 0.5%)
x, y = f.to_xy(LAT0 + 0.001, LON0)
h = haversine_m(LAT0, LON0, LAT0 + 0.001, LON0)
check(abs(x) < 0.01 and abs(y - h) / h < 0.005, "0.001 deg north -> %.2f m north (haversine %.2f m)" % (y, h))
check(110.5 < y < 111.3, "0.001 deg of latitude at 32.8 N is about 110.9 m (got %.2f)" % y)
x, y = f.to_xy(LAT0, LON0 + 0.001)
h = haversine_m(LAT0, LON0, LAT0, LON0 + 0.001)
check(abs(y) < 0.01 and abs(x - h) / h < 0.005, "0.001 deg east -> %.2f m east (haversine %.2f m)" % (x, h))

# round trips at 10 m, 100 m, 1 km
worst = 0.0
for (ex, ny) in [(10, 0), (0, 10), (-73.2, 41.9), (612.0, -804.0), (1000, 1000)]:
    la, lo = f.to_latlon(ex, ny)
    bx, by = f.to_xy(la, lo)
    worst = max(worst, math.hypot(bx - ex, by - ny))
check(worst < 1e-3, "xy -> latlon -> xy round trip error %.2e m (< 1 mm; tiny earth-curvature term)" % worst)

# distance check over 1 km against haversine
la, lo = f.to_latlon(600.0, 800.0)
h = haversine_m(LAT0, LON0, la, lo)
check(abs(1000.0 - h) / 1000.0 < 0.005, "1 km diagonal matches haversine within 0.5%% (%.2f m)" % h)

# angles
check(abs(wrap_pi(3 * math.pi) - math.pi) < 1e-9, "wrap_pi(3 pi) = pi")
check(abs(wrap_pi(-3 * math.pi / 2) - math.pi / 2) < 1e-9, "wrap_pi(-3pi/2) = pi/2")
check(abs(ned_yaw_to_enu(0.0) - math.pi / 2) < 1e-9, "NED north (0) -> ENU pi/2")
check(abs(ned_yaw_to_enu(math.pi / 2)) < 1e-9, "NED east (pi/2) -> ENU 0")
check(abs(abs(ned_yaw_to_enu(math.pi)) - math.pi / 2) < 1e-9 and ned_yaw_to_enu(math.pi) < 0, "NED south -> ENU -pi/2")
check(abs(enu_yaw_to_ned(ned_yaw_to_enu(1.234)) - 1.234) < 1e-9, "NED <-> ENU round trip")

done()
