# Ventuno Q Donkey Car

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
- **Auto mode:** ROS 2 sends steering and throttle commands to the STM32 over the Bridge. The STM32 still owns the failsafe.

## Status

| Piece | Status |
|---|---|
| ROS 2 Jazzy on the Ventuno Q | Done |
| Cube Orange+ IMU into ROS 2 (MAVROS) | Done, rate tuning in progress |
| Manual driving through the STM32 (CRSF in, PWM out, failsafe) | In progress |
| OAK-D-LR in ROS 2 | Planned |
| Obstacle detection | Planned |
| Autonomous driving + obstacle avoidance | Planned |

## Repo layout

| Folder | What goes there |
|---|---|
| `stm32/` | Arduino App Lab apps / sketches for the STM32H5 (manual drive, failsafe, Bridge) |
| `ros2_ws/src/` | Our ROS 2 packages (drivers, perception, control) |
| `docs/` | Wiring, setup steps, channel maps, test notes |
| `scripts/` | Setup and launch helper scripts |

## Hardware

- Arduino Ventuno Q (Qualcomm Dragonwing IQ-8275 + STM32H5F5), Ubuntu 24.04
- Pixhawk Cube Orange+ (used only as an IMU)
- RadioMaster Pocket + RP3 V2 (ELRS 2.4 GHz)
- Luxonis OAK-D-LR
- Donkey car chassis with steering servo and ESC

## Safety rules

- Test with wheels off the ground after any change to driving code or wiring.
- Throttle is capped low until failsafe and arming are tested.
- Never commit passwords, Wi-Fi credentials, tokens or NTRIP logins.

## Team

MesaFSD, San Diego Mesa College.
