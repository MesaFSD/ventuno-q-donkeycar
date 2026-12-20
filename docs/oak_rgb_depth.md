*Author*: Kseniia Oblasova
*Date*: December 20th, 2026

**Disclaimer**: The scripts mentioned in this document were coded with the help of Open AI's Astra 6.3 model on a High level of reasoning. I checked the code and wrote this documentation file while conversing with the model; comments in the scripts have been written by me as well. Mistakes could be possible, so more testing needs to be done. To write the code, the model used official Luxonis documentation. 

## OAK-D LR – Data Acquisition and Preprocessing

In order to use the input from our OAK-D LR camera for perception, we need to first preprocess it. *OAK-D LR has 3 separate camers*: the center one captures the color image, left and right camera capture the scene from different perspectives which allows to calulcate depth. 

The input image is being processed in two separate NumPy arrays that capture 1) rgb values (meaning color, a 3D array) and 2) depth in mm (a 2D array).

| | RGB image | Depth map |
|---|---|---|
| Shape | `(400, 640, 3)` | `(400, 640)` |
| Data type | `uint8` | `uint16` |
| Each pixel contains | Red, green, blue values | Depth in millimeters |
| Purpose | Understand what we see | Understand how far away it is |

So, for example, you could take a pair of pixels in your input image corresponding to, say, cone

- pair.rgb[200, 320] would return [255, 120, 0]
- pair.depth_mm[200, 320] would return 2500

Giving us color of the cone (orange) and how far away we are from it (2.5 meters in this example).

At the moment, there are 3 scripts dedicated to this task (one of them is test)

| Script | Responsibility |
|---|---|
| [`oak_rgbd.py`](../apps/drive_fsd/python/oak_rgbd.py) | Establishes communication with the camera, configures processing and retrieves synchronized RGB and depth arrays. |
| [`preview_rgbd.py`](../apps/drive_fsd/python/preview_rgbd.py) | Allows us to visually inspect the data and evaluate camera performance. |
| [`test_oak_rgbd.py`](../apps/drive_fsd/python/test_oak_rgbd.py) | Uses artificially generated data to verify that our processing code behaves correctly without physical hardware. |

*Some things in the code I would address in the future aka THOUGHTS*:
- our current resolution is 640 x 400 pixels (because this is what they use in Luxonis official example), but we might change that later for out needs. Trade-off: more computation. We could also pick different resolution sizes for RGB vs depth. We can also change how many frames we request per second.
- we catch several exceptions in `oak_rgbd.py` which we might need to somehow address in the future
