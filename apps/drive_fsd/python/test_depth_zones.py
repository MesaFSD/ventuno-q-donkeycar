"""Tests for zones_from_depth with synthetic depth images. Run: python3 test_depth_zones.py"""
import numpy as np
from depth_zones import zones_from_depth

fails = 0


def check(cond, msg):
    global fails
    print(("ok:   " if cond else "FAIL: ") + msg)
    if not cond:
        fails += 1


H, W = 400, 640
img = np.full((H, W), 8000, np.uint16)          # everything 8 m away
l, c, r = zones_from_depth(img)
check(abs(l - 8) < 0.01 and abs(c - 8) < 0.01 and abs(r - 8) < 0.01, "flat 8 m scene -> 8, 8, 8")

img2 = img.copy()
img2[150:260, 280:360] = 1500                     # box 1.5 m away in the center
l, c, r = zones_from_depth(img2)
check(abs(c - 1.5) < 0.01 and l > 7 and r > 7, "box in center -> center 1.5 m, sides clear (%.2f %.2f %.2f)" % (l, c, r))

img3 = img.copy()
img3[150:260, 20:120] = 900                       # something on the left
l, c, r = zones_from_depth(img3)
check(abs(l - 0.9) < 0.01 and c > 7, "object on left -> left 0.9 m")

img4 = img.copy()
img4[::50, ::50] = 300                            # a few noisy near pixels
l, c, r = zones_from_depth(img4)
check(c > 7, "a few noisy pixels do not trigger a stop (center %.2f)" % c)

img5 = img.copy()
img5[:, 213:426] = 0                              # center has no depth at all
l, c, r = zones_from_depth(img5)
check(c is None and l > 7, "center with no depth -> None (unknown)")

img6 = img.copy()
img6[300:, :] = 400                               # floor rows below the band
l, c, r = zones_from_depth(img6)
check(c > 7, "floor below the band is ignored")

print("\n%d FAILED" % fails if fails else "\nALL PASSED")
raise SystemExit(1 if fails else 0)
