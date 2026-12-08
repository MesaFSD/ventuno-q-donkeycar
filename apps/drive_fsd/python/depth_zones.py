"""Depth sources: give (left_m, center_m, right_m, timestamp) = nearest obstacle per zone.

FakeDepth: scripted distances for bench tests (no camera).
OakDepth:  OAK-D-LR stereo depth (DepthAI v3). UNTESTED on hardware: first thing to try Friday.
zones_from_depth(): turns one depth image (mm, 0 = unknown) into the three distances.
                    This part is tested with synthetic images in test_depth_zones.py.

CHECK FRIDAY:
- Camera mounting height/tilt -> BAND_TOP/BAND_BOTTOM (rows that see obstacles, not the floor/sky).
- OAK-D-LR minimum depth vs. AvoidConfig.stop_m (closer than the minimum reads as 0 = unknown,
  which the avoider treats as "stop" after 0.3 s, so it fails safe).
"""
import time

BAND_TOP = 0.35      # fraction of image height: top of the rows we look at
BAND_BOTTOM = 0.70   # bottom of the rows we look at (below this is mostly floor)
ZONE_SPLIT = (1 / 3, 2 / 3)   # left | center | right column split
NEAR_PERCENTILE = 5  # "nearest" = 5th percentile, so a few noisy pixels don't trigger a stop
MIN_VALID_FRAC = 0.02  # a zone needs at least 2% valid pixels, else it is unknown (None)
MAX_M = 15.0


def zones_from_depth(depth_mm):
    """depth_mm: 2D array, uint16 millimeters, 0 = no reading. Returns (left, center, right) in m or None."""
    import numpy as np   # imported here so bench modes run without numpy
    h, w = depth_mm.shape
    band = depth_mm[int(h * BAND_TOP):int(h * BAND_BOTTOM), :]
    c1, c2 = int(w * ZONE_SPLIT[0]), int(w * ZONE_SPLIT[1])
    out = []
    for zone in (band[:, :c1], band[:, c1:c2], band[:, c2:]):
        valid = zone[zone > 0]
        if valid.size < MIN_VALID_FRAC * zone.size:
            out.append(None)
            continue
        m = float(np.percentile(valid, NEAR_PERCENTILE)) / 1000.0
        out.append(min(m, MAX_M))
    return tuple(out)


class FakeDepth:
    """Scripted scene that repeats every 30 s: clear, obstacle appears ahead-left, gets close, clears."""

    def __init__(self):
        self.t0 = time.monotonic()

    def get(self):
        t = (time.monotonic() - self.t0) % 30.0
        if t < 8:
            l, c, r = 8.0, 8.0, 8.0                    # clear
        elif t < 16:
            c = max(0.6, 4.0 - (t - 8) * 0.5)          # obstacle closing in, right is open
            l, r = c + 0.5, 8.0
        elif t < 20:
            l, c, r = 0.5, 0.5, 0.5                    # blocked: should stop
        elif t < 22:
            l, c, r = None, None, None                 # camera dropout: should stop
        else:
            l, c, r = 8.0, 8.0, 8.0
        return l, c, r, time.monotonic()

    def close(self):
        pass


class OakDepth:
    """OAK-D-LR stereo depth via DepthAI v3. UNTESTED. Based on the v3 StereoDepth examples."""

    def __init__(self, fps=15):
        import depthai as dai
        self.pipeline = dai.Pipeline()
        stereo = self.pipeline.create(dai.node.StereoDepth).build(autoCreateCameras=True, fps=fps)
        self.q = stereo.depth.createOutputQueue(maxSize=2, blocking=False)
        self.pipeline.start()

    def get(self):
        msg = self.q.tryGet()
        if msg is None:
            return None
        l, c, r = zones_from_depth(msg.getFrame())
        return l, c, r, time.monotonic()

    def close(self):
        self.pipeline.stop()
