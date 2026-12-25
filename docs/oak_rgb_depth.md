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

*On results of depth test*:
- only about 40% of pixels are valid; this comes down to 1) the texture of an observed object (if it is just a blank wall, then there is not going to be much valid depth signal), 2) distance to an object (because it is a long range camera, it might be struggling to decipher depth for nearby objects), 3) light conditions (blurs, reflections, insufficient light) may mess up with the depth as well.
- validity of the pixels increases outside, where the lighting is better (goes from about 40% to 60-70%). However, if there are flares (too much light) or it is too dark, then validity decreases (tried with a flashlight and by covering cameras with hands).
- depth is currently very accurate, but I noticed that **validity of the pixels may increase when the object is 2-3 meters away (not 1)**, so perhaps we can calibrate the confidence of our driving decisions based on the quality of the input image from the camera

*Changing resolution*:
**SIZE = (1280, 800)**
**FPS = 15**

Very quickly overloads and loses connection although pixel validity does increase. The cord and connection is not an issue: it is fast enough, since I am using USB 3.0


**SIZE = (1280, 800)**
**FPS = 5**

Eww, absolutely terrible. I don't think going less than 15 frames per second is feasible for our needs. Very slow

**SIZE = (640, 400)**
**FPS = 30**

It does seem to be more responsive and fast. I think 30 FPS will be our upper boundary; everything past thhat is an overkill. 

*So, FPS must be between 15 and 30; to be determined as a result of future tests*

**SIZE = (960, 600)**
**FPS = 20**

Looks ok now. Hard to tell what resolution is going to be the best for us without actually testing on the real kart. We would need to experiment with this. 

From Luxonis official documentation

| Stereo depth preset | 640 × 400 | 1280 × 800 |
|---|---:|---:|
| Default | 30 FPS | 16 FPS |
| High Detail | 30 FPS | 16 FPS |
| Robotics | 34 FPS | 16 FPS |
| Fast Accuracy | 90 FPS | 30 FPS |
| Fast Density | 90 FPS | 30 FPS |

A resource to consider for FPS optimization: https://docs.luxonis.com/software-v3/depthai/tutorials/optimizing