"""Load waypoints from CSV and turn them into a dense path in local meters.

CSV format (header required, '#' lines are comments):
    lat,lon,speed
    32.803600,-117.169300,1.0
    32.803650,-117.169300,
speed (m/s) is optional per row; empty = use NavConfig.cruise_mps.
"""
import csv
import math
from typing import List, Optional, Tuple

from .geo import LocalFrame
from .types import Waypoint


class WaypointError(ValueError):
    pass


def load_csv(path) -> List[Waypoint]:
    with open(path, newline="") as f:
        lines = [ln for ln in f if ln.strip() and not ln.lstrip().startswith("#")]
    reader = csv.DictReader(lines)
    if reader.fieldnames is None:
        raise WaypointError("empty waypoint file")
    names = [n.strip().lower() for n in reader.fieldnames]
    if "lat" not in names or "lon" not in names:
        raise WaypointError("CSV header must contain lat and lon (got %s)" % reader.fieldnames)
    out = []
    for i, row in enumerate(reader, start=2):
        row = {k.strip().lower(): (v or "").strip() for k, v in row.items() if k is not None}
        try:
            lat, lon = float(row["lat"]), float(row["lon"])
        except ValueError:
            raise WaypointError("row %d: lat/lon not a number" % i)
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise WaypointError("row %d: lat/lon out of range" % i)
        sp = row.get("speed", "")
        speed = None
        if sp:
            speed = float(sp)
            if speed <= 0:
                raise WaypointError("row %d: speed must be > 0 (stop is handled at the end)" % i)
        out.append(Waypoint(lat, lon, speed))
    if len(out) < 2:
        raise WaypointError("need at least 2 waypoints")
    return out


def save_csv(path, waypoints: List[Waypoint]):
    with open(path, "w", newline="") as f:
        f.write("lat,lon,speed\n")
        for w in waypoints:
            f.write("%.8f,%.8f,%s\n" % (w.lat, w.lon, "" if w.speed is None else "%.2f" % w.speed))


class Path:
    """Dense path: points every `spacing` m, each with a target speed (or None) and arc length s."""

    def __init__(self, xy: List[Tuple[float, float]], speeds: List[Optional[float]], spacing: float = 0.25):
        if len(xy) < 2:
            raise WaypointError("need at least 2 points")
        self.pts = []
        self.spd = []
        for i in range(len(xy) - 1):
            (x0, y0), (x1, y1) = xy[i], xy[i + 1]
            seg = math.hypot(x1 - x0, y1 - y0)
            n = max(1, int(math.ceil(seg / spacing)))
            for k in range(n):
                f = k / n
                self.pts.append((x0 + f * (x1 - x0), y0 + f * (y1 - y0)))
                self.spd.append(speeds[i])
        self.pts.append(xy[-1])
        self.spd.append(speeds[-2])
        # drop exact duplicates (repeated waypoints)
        clean_p, clean_s = [self.pts[0]], [self.spd[0]]
        for p, s in zip(self.pts[1:], self.spd[1:]):
            if math.hypot(p[0] - clean_p[-1][0], p[1] - clean_p[-1][1]) > 1e-6:
                clean_p.append(p)
                clean_s.append(s)
        if len(clean_p) < 2:
            raise WaypointError("all waypoints are the same point")
        self.pts, self.spd = clean_p, clean_s
        self.s = [0.0]
        for i in range(1, len(self.pts)):
            self.s.append(self.s[-1] + math.hypot(self.pts[i][0] - self.pts[i - 1][0],
                                                  self.pts[i][1] - self.pts[i - 1][1]))
        self.length = self.s[-1]

    @staticmethod
    def from_waypoints(waypoints: List[Waypoint], frame: LocalFrame, spacing: float = 0.25) -> "Path":
        xy = [frame.to_xy(w.lat, w.lon) for w in waypoints]
        return Path(xy, [w.speed for w in waypoints], spacing)

    def nearest(self, x, y, start: int = 0, window_m: float = 1e9):
        """Closest point index, searching forward from `start` up to `window_m` of arc length.
        Projects onto segments, so the result is accurate between points too.
        Returns (index_of_segment_start, distance_m, s_along_path)."""
        best = (start, float("inf"), self.s[start])
        s_end = self.s[start] + window_m
        i = start
        while i < len(self.pts) - 1 and self.s[i] <= s_end:
            (x0, y0), (x1, y1) = self.pts[i], self.pts[i + 1]
            dx, dy = x1 - x0, y1 - y0
            L2 = dx * dx + dy * dy
            u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
            px, py = x0 + u * dx, y0 + u * dy
            d = math.hypot(x - px, y - py)
            if d < best[1]:
                best = (i, d, self.s[i] + u * math.sqrt(L2))
            i += 1
        return best

    def cross_track(self, x, y, i):
        """Signed distance from the segment i..i+1: + = car is LEFT of the path."""
        i = min(i, len(self.pts) - 2)
        (x0, y0), (x1, y1) = self.pts[i], self.pts[i + 1]
        dx, dy = x1 - x0, y1 - y0
        L = math.hypot(dx, dy) or 1e-9
        return (dx * (y - y0) - dy * (x - x0)) / L

    def index_at_s(self, s, start=0):
        i = start
        while i < len(self.s) - 1 and self.s[i + 1] < s:
            i += 1
        return i

    def point_at_s(self, s, start=0):
        s = max(0.0, min(self.length, s))
        i = self.index_at_s(s, start)
        if i >= len(self.pts) - 1:
            return self.pts[-1]
        seg = self.s[i + 1] - self.s[i]
        f = 0.0 if seg == 0 else (s - self.s[i]) / seg
        (x0, y0), (x1, y1) = self.pts[i], self.pts[i + 1]
        return (x0 + f * (x1 - x0), y0 + f * (y1 - y0))

    def curvature_at_s(self, s, ds=1.0):
        """Curvature (1/m) from three points ds apart. + = turning left (CCW)."""
        a = self.point_at_s(s - ds)
        b = self.point_at_s(s)
        c = self.point_at_s(s + ds)
        ab = math.hypot(b[0] - a[0], b[1] - a[1])
        bc = math.hypot(c[0] - b[0], c[1] - b[1])
        ca = math.hypot(a[0] - c[0], a[1] - c[1])
        if ab < 1e-6 or bc < 1e-6 or ca < 1e-6:
            return 0.0
        cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        return 2.0 * cross / (ab * bc * ca)

    def speed_at_s(self, s):
        return self.spd[self.index_at_s(max(0.0, min(self.length, s)))]
