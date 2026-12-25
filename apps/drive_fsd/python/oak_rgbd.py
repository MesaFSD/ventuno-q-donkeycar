"""
Person responsible for code generation: Kseniia Oblasova
For more info, refer to ventuno-q-donkeycar/docs/oak_rgb_depth.md
"""


from contextlib import contextmanager
from dataclasses import dataclass
from datetime import timedelta

import depthai as dai
import numpy as np

# size of our input image in pixels
#SIZE = (640, 400)
#SIZE = (1280, 800)
SIZE = (960, 600)

#FPS: frames per second requested from each camera
#FPS = 15
FPS = 20

# allowed time difference between an RGB frame and its corresponding depth frame
MAX_SKEW = timedelta(seconds=0.5 / FPS)


@dataclass(frozen=True)
class RGBDFrame:
    rgb: np.ndarray
    depth_mm: np.ndarray
    rgb_time: timedelta
    depth_time: timedelta


@contextmanager
def open_camera():
    with dai.Pipeline() as pipeline:
        # open three camera streams: center for color, left and right for depth
        center = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        left = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        right = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)

        # get RGB values for color
        color = center.requestOutput(SIZE, fps=FPS, enableUndistortion=True)

        # calculate depth and align it spacially
        stereo = pipeline.create(dai.node.StereoDepth)
        stereo.setLeftRightCheck(True)
        stereo.setSubpixel(False)
        stereo.setExtendedDisparity(True)
        left.requestOutput(SIZE, fps=FPS).link(stereo.left)
        right.requestOutput(SIZE, fps=FPS).link(stereo.right)
        color.link(stereo.inputAlignTo)

        # sync rgb values and depth by time
        sync = pipeline.create(dai.node.Sync)
        sync.setSyncThreshold(MAX_SKEW)
        sync.setSyncAttempts(-1)
        color.link(sync.inputs["color"])
        stereo.depth.link(sync.inputs["depth"])
        queue = sync.out.createOutputQueue(maxSize=1, blocking=False)

        pipeline.start()
        yield queue


"""
A function that inputs a queue (one pair) of data from the camera we open in the beginning of the task, 
converting them into four NumPy arrays that represent color, depth, and time
"""
def read_pair(queue):
    group = queue.tryGet()
    if group is None:
        return None

    color = group["color"]
    depth = group["depth"]
    tc, td = color.getTimestamp(), depth.getTimestamp()

    # verify that the RGB and depth frames are not far apart from each other time-wise
    if abs(tc - td) > MAX_SKEW:
        raise ValueError("Color and depth timestamps are too far apart")

    bgr = color.getCvFrame()
    depth_mm = depth.getFrame()
    width, height = SIZE

    # raise errors if dimensions or data type do not match
    if bgr.shape != (height, width, 3) or bgr.dtype != np.uint8:
        raise ValueError(f"Unexpected color frame: {bgr.shape}, {bgr.dtype}")
    if depth_mm.shape != (height, width) or depth_mm.dtype != np.uint16:
        raise ValueError(f"Unexpected depth frame: {depth_mm.shape}, {depth_mm.dtype}")

    rgb = bgr[:, :, ::-1].copy()
    return RGBDFrame(rgb, depth_mm, tc, td)
