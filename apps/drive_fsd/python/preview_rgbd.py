"""
Person responsible for code generation: Kseniia Oblasova
For more info, refer to ventuno-q-donkeycar/docs/oak_rgb_depth.md

This script is a testing and visualization tool for the camera pipeline

"""

import argparse
import time

import cv2
import numpy as np

from oak_rgbd import open_camera, read_pair

"""converts the matrix of camera depth values (capping them at 5 meters) and converts into values for vizualization"""
def depth_view(depth_mm):
    scaled = (np.minimum(depth_mm, 5000) * (255.0 / 5000)).astype(np.uint8)
    view = cv2.applyColorMap(255 - scaled, cv2.COLORMAP_TURBO)
    view[depth_mm == 0] = 0
    return view

"""estimates how far and object in the center of the image is away from us"""
def center_reading(depth_mm):
    # get dimensions of the input fram
    height, width = depth_mm.shape
    # calculate center coordinates
    x, y = width // 2, height // 2
    # select a patch of pixels surrounding the center of the frame (not one because data can be noisy)
    patch = depth_mm[y - 5:y + 6, x - 5:x + 6]
    valid = patch[patch > 0]
    if valid.size < patch.size / 2:
        return "unknown"
    # return the median path depth value (not mean, because may be affected by the outliers)
    return f"{np.median(valid) / 1000:.2f} m"


"""
Tests the oak_rgbd.py script

Success: right frame (depth) -> nearby objects are in warmer colors, distant objects in cooler
         terminal outputs valid depth values
"""
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()

    try:
        with open_camera() as queue:
            start = last = time.monotonic()
            count = 0
            while True:
                pair = read_pair(queue)
                now = time.monotonic()
                if pair is None:
                    if now - last > 5:
                        raise TimeoutError("No synced pair for 5 s. Check USB and camera logs.")
                    time.sleep(0.005)
                else:
                    last = now
                    count += 1
                    if now - start >= 1:
                        skew = abs(pair.rgb_time - pair.depth_time).total_seconds() * 1000
                        valid = np.mean(pair.depth_mm > 0)
                        print(f"{count / (now - start):.1f} pairs/s | skew {skew:.1f} ms | "
                              f"valid {valid:.1%} | center {center_reading(pair.depth_mm)}")
                        start, count = now, 0
                    if not args.headless:
                        color = cv2.cvtColor(pair.rgb, cv2.COLOR_RGB2BGR)
                        depth = depth_view(pair.depth_mm)
                        h, w = depth.shape[:2]
                        for image in (color, depth):
                            cv2.drawMarker(image, (w // 2, h // 2), (255, 255, 255), markerSize=11)
                        cv2.imshow("OAK-D LR | color and depth | q to quit", np.hstack((color, depth)))

                if not args.headless and cv2.waitKey(1) in (ord("q"), 27):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if not args.headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
