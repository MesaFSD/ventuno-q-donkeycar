"""
Person responsible for code generation: Kseniia Oblasova
For more info, refer to ventuno-q-donkeycar/docs/oak_rgb_depth.md

This script basically tests whether all the functions behave correctly

Status: all tests passed
"""

import unittest
from datetime import timedelta

import depthai as dai
import numpy as np

from oak_rgbd import MAX_SKEW, SIZE, read_pair
from preview_rgbd import center_reading, depth_view


def packet(array, kind, timestamp):
    frame = dai.ImgFrame()
    frame.setType(kind)
    frame.setHeight(array.shape[0])
    frame.setWidth(array.shape[1])
    frame.setData(array.view(np.uint8).ravel())
    frame.setTimestamp(timestamp)
    return frame


def sample(depth_mm, delay=timedelta(milliseconds=2)):
    width, height = SIZE
    bgr = np.zeros((height, width, 3), dtype=np.uint8)
    bgr[0, 0] = [10, 20, 30]
    t = timedelta(seconds=1)
    group = dai.MessageGroup()
    group["color"] = packet(bgr, dai.ImgFrame.Type.BGR888i, t)
    group["depth"] = packet(depth_mm, dai.ImgFrame.Type.RAW16, t + delay)
    return group


class CameraTests(unittest.TestCase):
    def setUp(self):
        self.queue = dai.MessageQueue(maxSize=1, blocking=False)
        self.depth = np.full(SIZE[::-1], 1250, dtype=np.uint16)

    def test_latest_pair_and_empty_queue(self):
        self.queue.send(sample(self.depth))
        self.depth[0, 0] = 0
        self.queue.send(sample(self.depth))
        pair = read_pair(self.queue)
        self.assertEqual(pair.rgb[0, 0].tolist(), [30, 20, 10])
        np.testing.assert_array_equal(pair.depth_mm, self.depth)
        self.assertEqual(pair.depth_time - pair.rgb_time, timedelta(milliseconds=2))
        self.assertIsNone(read_pair(self.queue))

    def test_bad_timing(self):
        self.queue.send(sample(self.depth, MAX_SKEW + timedelta(milliseconds=1)))
        with self.assertRaisesRegex(ValueError, "timestamps"):
            read_pair(self.queue)

    def test_wrong_depth_size(self):
        self.queue.send(sample(self.depth[:-1]))
        with self.assertRaisesRegex(ValueError, "depth frame"):
            read_pair(self.queue)

    def test_center_distance(self):
        self.depth[200, 320] = 6000
        self.assertEqual(center_reading(self.depth), "1.25 m")
        self.depth[195:201, 315:326] = 0
        self.assertEqual(center_reading(self.depth), "unknown")

    def test_display_preserves_raw_depth(self):
        self.depth[0, :3] = [0, 5000, 9000]
        before = self.depth.copy()
        view = depth_view(self.depth)
        self.assertEqual(view[0, 0].tolist(), [0, 0, 0])
        np.testing.assert_array_equal(view[0, 1], view[0, 2])
        np.testing.assert_array_equal(self.depth, before)


if __name__ == "__main__":
    unittest.main()
