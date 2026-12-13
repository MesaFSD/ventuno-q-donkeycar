"""Waypoint navigation for the MesaFSD donkey car (template).

Pure Python (standard library only), so the same code runs:
  - on a laptop (simulation + tests),
  - in the App Lab app on the Ventuno Q Linux side,
  - later inside a ROS 2 node.

Data flow (see docs/waypoints_plan.md):
  Cube EKF3 (GPS + IMU + dual-antenna yaw) -> PoseSource -> Mission -> Command
  Command = (steer_pct, thr_pct, reason) -> later sent to the STM32 as auto_cmd.
  The STM32 keeps the final say: arming, caps, 200 ms timeout, radio override, kill.

Conventions (used everywhere in this package):
  - Positions in meters, local ENU frame: x = East, y = North, origin = first waypoint.
  - Heading (yaw) in radians, ENU: 0 = facing East, counter-clockwise positive.
    ArduPilot/MAVLink headings are NED (0 = North, clockwise); convert with geo.ned_yaw_to_enu().
  - steer_pct: -100 full left .. +100 full right (same as drive_fsd / avoid.py).
  - thr_pct: 0 .. 100 forward. This package never asks for reverse.
"""
