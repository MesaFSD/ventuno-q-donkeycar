# Waypoint following + obstacle avoidance: plan

Goal: the donkey car follows a list of GPS waypoints and avoids obstacles on the way, using the same
safety layer as manual mode. Then the same software moves to the main kart.

## Data flow
```
UM982 dual-antenna GNSS ─┐
Cube internal IMU ───────┼─> Cube Orange+ ArduPilot EKF3 (sensor fusion)
                         │      GPS_TYPE2=24, COMPASS_ENABLE=0, EK3_SRC1_YAW=2
                         ▼
        fused position + heading + velocity  (MAVLink GLOBAL_POSITION_INT, EKF_STATUS_REPORT)
                         │  USB
                         ▼
   Ventuno Linux: PoseSource (MAVROS topics in ROS 2, or pymavlink directly)  <- NOT DECIDED
                         │  Pose (x, y, yaw, speed, t, valid)
                         ▼
   Mission: pure pursuit + speed + safety aborts  ──┐
   OAK-D-LR depth -> zones -> Avoider (drive_fsd) ──┴─> Arbiter -> Command (steer %, throttle %)
                         │  Bridge auto_cmd, 20 Hz
                         ▼
   STM32 (drive_fsd sketch): ARMED + AUTO only, caps, 200 ms timeout, radio override, kill
```
The Cube does the fusion. The Ventuno only reads the result. Nothing on the Linux side can
bypass the STM32's arming, caps, timeout or the radio.

## Decision still open: how the Ventuno reads the pose
| Option | For | Against |
|---|---|---|
| ROS 2 / MAVROS (`MavrosPoseSource`) | MAVROS already runs on the board; ROS 2 logging and Foxglove later | Unconfirmed that App Lab's Python container can use rclpy; may need a separate ROS 2 node + a bridge |
| Direct MAVLink (`MavlinkPoseSource`) | No ROS needed inside the app; simple | Only one program can own the Cube's USB port (stop MAVROS, or use a second Cube serial port) |
Both have their message-to-Pose conversion written and tested. Test both on the board, then pick.

MAVROS topics: `/mavros/global_position/global` (NavSatFix), `/mavros/global_position/compass_hdg`
(Float64, deg, 0 = North, CW), `/mavros/local_position/velocity_local` (TwistStamped, ENU).
MAVLink: `GLOBAL_POSITION_INT` (lat/lon degE7, vx North / vy East cm/s, hdg cdeg, 65535 = unknown),
`EKF_STATUS_REPORT` (health flags).

## Measurements needed (fill into nav/config.py)
- [ ] `wheelbase_m`: front axle to rear axle (tape measure)
- [ ] `max_steer_deg`: front wheel angle at full steering (after the goBILDA servo limits are set)
- [ ] `thr_deadband_pct`: lowest AUTO throttle % that starts the car rolling
- [ ] `thr_pct_per_mps`: throttle % per m/s (timed runs at 2 to 3 throttle settings)
- [ ] GNSS: UM982 antenna spacing on the car, fix type (RTK or not), heading quality
- [ ] Real position noise with the car standing still (to set `max_cross_track_m`, `arrive_radius_m`)

## Safety rules built in
- Mission starts only when a person calls `start()`. Aborts are latched (a person restarts).
- Abort if: no valid pose, pose older than 0.3 s, more than 2 m off the path, outside the geofence.
- Never reverse. Never more throttle than `auto_fwd_cap_pct` (STM32 AUTO cap, 15%).
- Obstacle STOP always wins. With `require_avoid = True`, no obstacle data = stop.
- After avoiding, no turning back toward the obstacle side for `rejoin_hold_m`, and never turning
  toward a side the camera sees closer than `side_guard_m` (the camera cannot see beside the car).
- The STM32 still enforces everything again (arming, caps, 200 ms timeout, radio override, kill).

## Test results (simulation, Dec 13 2026)
- Geo: lat/lon to meters agrees with great-circle distance within 0.5%; round trip < 1 mm at 1 km.
- Example 48 m loop: finished, max cross-track 0.07 m (0.18 m with 5 cm GPS noise).
- Straight line from 1 m off: converges. Circle R=4 m: 0.01 m. S-curve: 0.03 m.
- Obstacle 0.3 m radius on the path at offsets -0.5..+0.5 m: finished every time, closest approach
  0.43 to 0.48 m from the car's rear-axle point (about 0.28 m real clearance for a 0.3 m wide car).
- Wall across the path: stops without contact, never reverses, does not claim FINISHED.
- Pose freeze, invalid pose, off path, geofence: all abort and stop.

These are simulation results with placeholder car numbers. They show the logic is right, not that
the real car will track this well. Real tuning happens after the measurements above.

## Known limitations
- The avoider (drive_fsd `avoid.py`) only has 3 depth zones. With an obstacle almost dead ahead it can
  pick the wrong side on a tie and then stop safely in front of it. Fix later: more zones or the
  obstacle's bearing from the depth image.
- Without RTK, GPS position is off by about 1 to 2 m: fine for an open lot, too loose for a tight course.
- Waypoint files: CSV only for now (QGroundControl and Google Earth KML loaders can be added).

## Order of work (after manual mode is done)
1. Measure the car numbers above; update `nav/config.py`; re-run the tests.
2. UM982 into the Cube; check EKF3 health and heading on the bench.
3. Try both PoseSource options on the board; pick one; finish it.
4. Add the drive_fsd STM32 sketch to this app; `send()` calls `Bridge.call("auto_cmd", ...)`.
5. Wheels-up: mission runs, STM32 in AUTO, stick override and timeout still work.
6. Open lot, slow (cruise 0.5 m/s): straight line, then the loop, then with a cardboard obstacle.
