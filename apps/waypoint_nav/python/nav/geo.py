"""Lat/lon <-> local meters (ENU), and heading helpers.

Uses the exact WGS84 ellipsoid (geodetic -> ECEF -> ENU), not a flat-earth shortcut,
so it stays accurate over a whole track. Altitude is ignored (set to 0): the car drives
on the ground and only x/y matter.
"""
import math

# WGS84
_A = 6378137.0                 # semi-major axis, m
_F = 1.0 / 298.257223563       # flattening
_E2 = _F * (2.0 - _F)          # first eccentricity squared


def _to_ecef(lat_deg, lon_deg, h=0.0):
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    s, c = math.sin(lat), math.cos(lat)
    n = _A / math.sqrt(1.0 - _E2 * s * s)
    return ((n + h) * c * math.cos(lon), (n + h) * c * math.sin(lon), (n * (1.0 - _E2) + h) * s)


def _from_ecef(x, y, z):
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - _E2))
    for _ in range(6):   # converges to < 1e-12 rad in a few steps near the surface
        s = math.sin(lat)
        n = _A / math.sqrt(1.0 - _E2 * s * s)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - _E2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon)


class LocalFrame:
    """ENU frame centered at an origin lat/lon. x = East (m), y = North (m)."""

    def __init__(self, lat0_deg, lon0_deg):
        self.lat0 = lat0_deg
        self.lon0 = lon0_deg
        self._o = _to_ecef(lat0_deg, lon0_deg)
        la, lo = math.radians(lat0_deg), math.radians(lon0_deg)
        self._sla, self._cla = math.sin(la), math.cos(la)
        self._slo, self._clo = math.sin(lo), math.cos(lo)

    def to_xy(self, lat_deg, lon_deg):
        X, Y, Z = _to_ecef(lat_deg, lon_deg)
        dx, dy, dz = X - self._o[0], Y - self._o[1], Z - self._o[2]
        e = -self._slo * dx + self._clo * dy
        n = -self._sla * self._clo * dx - self._sla * self._slo * dy + self._cla * dz
        return e, n

    def to_latlon(self, x, y):
        # ENU (up = 0) back to ECEF, then to geodetic
        dX = -self._slo * x - self._sla * self._clo * y
        dY = self._clo * x - self._sla * self._slo * y
        dZ = self._cla * y
        return _from_ecef(self._o[0] + dX, self._o[1] + dY, self._o[2] + dZ)


def haversine_m(lat1, lon1, lat2, lon2):
    """Great-circle distance (spherical earth, R = 6371008.8 m). Good for sanity checks."""
    r = 6371008.8
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


def wrap_pi(a):
    """Wrap an angle to (-pi, pi]."""
    a = math.fmod(a + math.pi, 2 * math.pi)
    if a <= 0:
        a += 2 * math.pi
    return a - math.pi


def ned_yaw_to_enu(yaw_ned_rad):
    """ArduPilot/MAVLink heading (0 = North, clockwise +) -> ENU yaw (0 = East, CCW +)."""
    return wrap_pi(math.pi / 2 - yaw_ned_rad)


def enu_yaw_to_ned(yaw_enu_rad):
    return wrap_pi(math.pi / 2 - yaw_enu_rad)
