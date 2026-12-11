# Ventuno Q Donkey Car

## SSH into the Ventuno Q

**In the lab (TeamInspiration Wi-Fi):**
```
ssh arduino@192.168.0.118
```

Other networks: `ssh arduino@<board-ip>`

- **User:** `arduino`
- **Hostname:** `FSD-VENTUNO` (try `ssh arduino@FSD-VENTUNO.local` if mDNS works on your network)
- **IP depends on the network:** phone hotspot `172.20.10.2`, lab Wi-Fi (TeamInspiration) `192.168.0.118`. Run `hostname -I` in the App Lab board terminal (`>_`) to check.
- **Password:** not stored here (public repo). Ask Marcus or check the private "Ventuno Q doc".

MesaFSD's test platform for moving our autonomy stack off ArduRover and onto our own software running on the **Arduino Ventuno Q**. Everything we build here gets proven on the donkey car first, then moved to the main go-kart for the Autonomous Karting Series (AKS).

## End goal

Have the donkey car drive itself and **avoid obstacles using computer vision**:

- A front **OAK-D-LR** depth camera sees the track and anything in the way.
- The Ventuno Q's Linux side runs **ROS 2 Jazzy**: perception, localization and path following.
- The Ventuno Q's **STM32H5** handles the real-time side: reading the RC receiver, driving the steering servo and ESC, and stopping the car safely if anything goes wrong.
- The RC remote can always take over.

## How it fits together

```
RadioMaster Pocket --(ELRS)--> RP3 receiver --(CRSF)--> STM32H5 --(PWM)--> steering servo + ESC
                                                          ^
                                                          | RPC Bridge
                                                          v
OAK-D-LR camera --(USB)--> Ventuno Q Linux (ROS 2 Jazzy) <--(USB, MAVROS)-- Pixhawk Cube Orange+ (IMU only)
```

- **Manual mode:** runs entirely on the STM32. Works even if Linux is still booting or crashes.
- **Auto mode:** Linux sends steering and throttle commands to the STM32 over the Bridge. The STM32 still owns the failsafe.

## Status

| Piece | Status |
|---|---|
| ROS 2 Jazzy on the Ventuno Q | Done |
| Cube Orange+ IMU into ROS 2 (MAVROS) | Done, rate tuning in progress |
| Manual + auto drive firmware (`apps/drive_fsd`): arming, failsafe, caps, auto timeout, kill | Runs on the board with fake radio input. Real RP3, servo and ESC: next |
| Drive Station dashboard (status, kill switch, board health) | Runs on the board |
| Obstacle avoidance from depth (left/center/right zones) | Written and simulation-tested, camera not connected yet |
| OAK-D-LR depth on the Ventuno Q | Code written, untested on hardware |
| Hardware PWM for servo/ESC (bench version uses software pulses) | Needs pins confirmed |

## Repo layout

| Folder | What goes there |
|---|---|
| `apps/drive_fsd/` | Main App Lab app: `sketch/` (STM32), `python/` (Linux side), `assets/` copy of the dashboard, `tests/` |
| `stm32/` | Earlier single-sketch tests (RC read test, first manual drive) |
| `ros2_ws/src/` | Our ROS 2 packages (drivers, perception, control) |
| `docs/` | Wiring, setup steps, channel maps, test notes |
| `scripts/` | Setup and launch helper scripts |

## Running Drive_FSD in App Lab

1. Create an app and add the **WebUI - HTML** brick.
2. Copy `apps/drive_fsd/sketch/sketch.ino` into the sketch, the files in `apps/drive_fsd/python/` into the python folder, and `apps/drive_fsd/python/index.html` into `assets/index.html`.
3. In `main.py` pick `MODE`: `sweep` (bench, no camera), `avoid_fake`, or `avoid_oak`.
4. Run, then open `http://<board-ip>:7000` for the dashboard.

Tests (no board needed): `g++ -std=c++17 -DTEST_LOOPBACK=0 -I. test_auto.cpp` in `apps/drive_fsd/tests/`, and `python3 test_*.py` in `apps/drive_fsd/python/`.

## Hardware

- Arduino Ventuno Q (Qualcomm Dragonwing IQ-8275 + STM32H5F5), Ubuntu 24.04
- Pixhawk Cube Orange+ (used only as an IMU)
- RadioMaster Pocket + RP3 V2 (ELRS 2.4 GHz)
- Luxonis OAK-D-LR
- Donkey car chassis with steering servo and ESC

## Safety rules

- Test with wheels off the ground after any change to driving code or wiring.
- Throttle is capped low until failsafe and arming are tested (manual 30%, auto 15%, auto never reverses).
- The dashboard kill switch is a software stop over Wi-Fi. It is not a hardware E-stop. The radio arm switch (SA) is the primary stop.
- Never commit passwords, Wi-Fi credentials, tokens or NTRIP logins.

## Team

MesaFSD, San Diego Mesa College.
