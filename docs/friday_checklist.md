# Friday checklist (donkey car: manual, then auto with depth)

Wheels OFF the ground for every first test. Radio in hand, arm switch reachable.

## 1. Find out (tell Claude)
- [ ] ESC model: ______  Needs "double tap" (brake, neutral, reverse) to reverse? ____
- [ ] Steering servo model: ______
- [ ] RP3 output set to CRSF (not SBUS)? Baud: ______ (default 420000)
- [ ] Channel map on the Pocket (watch the Serial Monitor of rc_read_test):
  - right stick left/right = ch __ , right stick up/down = ch __
  - arm switch (SA) = ch __ , mode switch (SB) = ch __
- [ ] Pins used on the Ventuno: steering = D__ , ESC = D__ , RP3 TX -> D0
- [ ] Power: what powers the servo (ESC BEC?) and is ground shared with the Ventuno?
- [ ] Signal levels: Ventuno is 3.3 V. Does the ESC/servo accept 3.3 V signal?
- [ ] Camera mount: height above ground ____ cm, tilt ____ degrees

## 2. Edit (CONFIG block of apps/drive_fsd/sketch/sketch.ino)
- [ ] STEER_CH, THR_CH, ARM_CH, MODE_CH, STEER_PIN, ESC_PIN, CRSF_BAUD
- [x] TEST_LOOPBACK 0 (now the default)
- [x] Pulses: emitPulses() sends both pulses every 20 ms, clamped to 1000..2000 us, interrupts paused only during the pulse. If the sketch will not build, set PULSE_LOCK_IRQ 0.
- [ ] Later: Zephyr hardware PWM

## 3. Manual test order
Power-up order: Ventuno running drive_fsd FIRST (sends 1500 us neutral), THEN battery into the ESC and ESC switch on.
Wiring: servo white -> D3, ESC white -> D5, both blacks -> Ventuno GND, servo red <-> ESC red ONLY (6 V BEC). RP3: TX -> D0, 5V, GND.
1. [ ] rc_read_test with real RP3 on D0: link OK, sticks move the right channels
2. [ ] drive_fsd: BOOT 3 s, DISARMED, arm with switch -> ARMED
3. [ ] Steering direction right? If not STEER_INVERT 1. End points not binding? Lower STEER_RANGE_US.
4. [ ] Throttle forward/reverse direction right? If not THR_INVERT 1. ESC neutral at 1500 (calibrate ESC if needed).
5. [ ] Turn the radio off: wheels stop within ~0.2 s
6. [ ] Arm switch low: wheels stop at once
7. [ ] On the ground, slow drive

## 4. Auto test order (main.py on the Linux side)
1. [ ] MODE = "sweep", wheels up, mode switch AUTO: wheels follow the sweep, stop during the 1 s silent part
2. [ ] Move a stick while in AUTO: manual takes over
3. [ ] Camera: install (below), MODE = "avoid_oak", walk in front of the camera: zones change, STOP when close
4. [ ] On the ground, AUTO, object ahead: car slows, steers or stops
5. [ ] Tune AvoidConfig (python/avoid.py): stop_m, cruise_pct, min_move_pct

## Camera setup on the Ventuno (can be done before Friday)
```
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | sudo tee /etc/udev/rules.d/80-movidius.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```
App Lab installs python/requirements.txt (depthai, numpy) into the app's own environment.
