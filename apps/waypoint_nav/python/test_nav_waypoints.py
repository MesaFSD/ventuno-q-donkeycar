"""Tests for nav/waypoints.py. Run: python3 test_nav_waypoints.py"""
import math
import os
import tempfile

from nav.waypoints import Path, WaypointError, load_csv
from testutil import check, done

HERE = os.path.dirname(os.path.abspath(__file__))

# ---- example file ----
wps = load_csv(os.path.join(HERE, "waypoints", "example_loop.csv"))
check(len(wps) == 13, "example loop loads 13 waypoints")
check(wps[0].speed == 1.0 and wps[1].speed is None, "speed column: set on row 1, empty on row 2")


def bad(text, why):
    with tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False) as f:
        f.write(text)
        name = f.name
    try:
        load_csv(name)
        check(False, "rejects " + why)
    except WaypointError:
        check(True, "rejects " + why)
    finally:
        os.remove(name)


bad("x,y\n1,2\n3,4\n", "missing lat/lon header")
bad("lat,lon\n32.8,-117.1\n", "only one waypoint")
bad("lat,lon\n95,-117.1\n32.8,-117.1\n", "latitude out of range")
bad("lat,lon\nabc,-117.1\n32.8,-117.1\n", "non-number")
bad("lat,lon,speed\n32.8,-117.1,-1\n32.81,-117.1,\n", "negative speed")

# ---- Path geometry ----
p = Path([(0, 0), (10, 0)], [None, None], 0.25)
check(abs(p.length - 10) < 1e-9 and len(p.pts) == 41, "10 m line -> 41 points every 0.25 m")
i, d, s = p.nearest(3.1, 0.5)
check(abs(d - 0.5) < 1e-9 and abs(s - 3.1) < 1e-9, "nearest projects onto the segment (d=0.5, s=3.1)")
check(abs(p.cross_track(3.0, 1.0, i) - 1.0) < 1e-9, "cross-track + when the car is LEFT of the path")
check(abs(p.cross_track(3.0, -1.0, i) + 1.0) < 1e-9, "cross-track - when the car is RIGHT of the path")
check(p.point_at_s(4.6) == (4.6, 0.0) or abs(p.point_at_s(4.6)[0] - 4.6) < 1e-9, "point_at_s(4.6) on a line")
check(p.point_at_s(99) == p.pts[-1], "point_at_s past the end clamps to the last point")

# circle R = 5, counter-clockwise -> curvature +0.2
R = 5.0
xy = [(R * math.cos(math.radians(a)), R * math.sin(math.radians(a))) for a in range(0, 181, 5)]
c = Path(xy, [None] * len(xy), 0.25)
k = c.curvature_at_s(c.length / 2)
check(abs(k - 1 / R) < 0.01, "circle R=5 CCW (5 deg chords): curvature %.3f (expect +0.200 within 5%%)" % k)
cw = Path(list(reversed(xy)), [None] * len(xy), 0.25)
kc = cw.curvature_at_s(cw.length / 2)
check(abs(kc + 1 / R) < 0.01, "same circle clockwise: curvature %.3f (expect -0.200)" % kc)

# forward-only search: a hairpin where the return leg passes 1 m from the start
hp = Path([(0, 0), (10, 0), (10, 1), (0, 1)], [None] * 4, 0.25)
i_out, _, s_out = hp.nearest(5.0, 0.9, start=0, window_m=3.0)
check(s_out < 8.0, "near the start, a short window does not jump to the return leg (s=%.1f)" % s_out)
i_back, _, s_back = hp.nearest(5.0, 0.9, start=hp.index_at_s(15.0), window_m=5.0)
check(s_back > 11.0, "later in the run, the return leg is found (s=%.1f)" % s_back)

# duplicate waypoints are tolerated
d = Path([(0, 0), (0, 0), (5, 0)], [None] * 3, 0.25)
check(abs(d.length - 5.0) < 1e-9, "repeated waypoint does not break the path")

done()
