# Waypoint_Nav_FSD (template, simulation only)

GPS waypoint following for the donkey car, with obstacle avoidance blended in.
**Status: template. Runs in simulation only. It does not drive the car and has no STM32 sketch yet.**
Finish manual mode in `apps/drive_fsd` first. Full plan: `docs/waypoints_plan.md`.

## What is here
```
python/
  main.py                App Lab entry (real-time sim, prints status). Also runs on a laptop.
  requirements.txt       standard library only for now
  waypoints/example_loop.csv   made-up 20 m x 10 m loop (lat,lon,speed)
  nav/
    config.py            ALL tuning numbers (MEASURE / TUNE marked)
    types.py             Pose, Command, Waypoint
    geo.py               lat/lon <-> local meters (WGS84 ENU), heading conversions
    waypoints.py         CSV loader, dense Path (nearest point, cross-track, curvature)
    vehicle_model.py     kinematic bicycle model (sim) + steer/throttle conversions
    pure_pursuit.py      steering (adaptive lookahead)
    speed.py             target speed (curves, end of path) + throttle PI
    arbiter.py           path vs obstacle avoidance (STOP > AVOID > path, side guard, hold)
    mission.py           IDLE / FOLLOWING / FINISHED / ABORTED + safety aborts
    pose_source.py       Sim (working), MAVROS and MAVLink (templates, conversions tested)
    sim.py               closed-loop sim, obstacles, plots
  test_nav_*.py          tests (all pass)
```

## Run on a laptop
```
cd apps/waypoint_nav/python
python3 main.py                                   # real-time sim, Ctrl+C to stop
python3 -m nav.sim --plot run.png                 # fast sim + plot (needs matplotlib)
python3 -m nav.sim --obstacle 12,0.2,0.3 --plot obs.png
for t in test_nav_*.py; do python3 $t || break; done
```
Obstacle runs and `test_nav_sim.py` use `apps/drive_fsd/python/avoid.py` (found through the repo layout).

## Set up in App Lab (sim only)
1. App Lab: **Create new App**, name it `Waypoint_Nav_FSD`. No bricks needed.
2. On the board:
   ```
   cd ~/ventuno-q-donkeycar && git pull && ls ~/ArduinoApps
   ```
   Find the new folder (likely `waypoint_nav_fsd`), then copy the Python side in (use the real folder name):
   ```
   cp -r ~/ventuno-q-donkeycar/apps/waypoint_nav/python/. ~/ArduinoApps/waypoint_nav_fsd/python/
   ```
3. Reopen the app in App Lab and press Run. The Python tab prints the sim status every 0.5 s.
   If App Lab requires a sketch, leave its default empty sketch. Nothing is sent to the STM32.

## Sign conventions
- x = East, y = North (m), origin = first waypoint. Yaw ENU: 0 = East, counter-clockwise +.
- `steer_pct` -100 left .. +100 right, `thr_pct` 0..100 (never reverse). Same as drive_fsd.
- Cube/MAVLink headings are NED (0 = North, clockwise): converted in `geo.ned_yaw_to_enu`.
