// servo_sweep: goBILDA 2000-0025-0003 dual mode servo test with HARDWARE PWM on D3. No radio, no ESC.
// CONTINUOUS 0 (servo in its default position mode): sweeps CENTER_US +/- RANGE_US back and forth.
//   goBILDA: about 0.15 degrees per us, so RANGE_US 150 = about +/- 22 degrees (small, safe for steering).
// CONTINUOUS 1 (only if the servo was switched to continuous mode with the goBILDA programmer):
//   spins one way, stops, spins the other way, stops (1000-2000 us, 1500 = stop).
// Power: servo red/black from the bench supply (6 V), supply minus also to Ventuno GND. White -> D3.
// DOES NOT TOUCH D5.
#include <Arduino_RouterBridge.h>
#include <zephyr/drivers/pwm.h>

#define CONTINUOUS 0
#define STEER_PIN D3
#define PERIOD_US 20000
#define CENTER_US 1500   // straight wheels (adjust after mounting)
#define RANGE_US 150     // sweep CENTER +/- this. Start small; raise slowly until full lock, no straining
#define STEP_US 3        // change per 20 ms. 3 -> about 2 s from one end to the other

#define SRV_PWM_SPEC(n, p, i) PWM_DT_SPEC_GET_BY_IDX(n, i),
#define SRV_PWM_PIN(n, p, i)                                                              \
  DIGITAL_PIN_GPIOS_FIND_PIN(DT_REG_ADDR(DT_PHANDLE_BY_IDX(DT_PATH(zephyr_user), p, i)), \
                             DT_PHA_BY_IDX(DT_PATH(zephyr_user), p, i, pin)),
static const struct pwm_dt_spec srvPwm[] = {
  DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwms, SRV_PWM_SPEC)};
static const pin_size_t srvPwmPins[] = {
  DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwm_pin_gpios, SRV_PWM_PIN)};
const int srvPwmCount = sizeof(srvPwm) / sizeof(srvPwm[0]);

int idx = -1;
int us = 1500;
int dir = 1;
uint32_t lastStepMs = 0, lastPrintMs = 0, phaseStartMs = 0;
int phase = 0;

int setPulse(uint32_t pulseUs) {
  if (idx < 0) return -1;
  return pwm_set(srvPwm[idx].dev, srvPwm[idx].channel, PWM_USEC(PERIOD_US), PWM_USEC(pulseUs),
                 srvPwm[idx].flags);
}

void setup() {
  Monitor.begin();
  delay(500);
  for (int i = 0; i < srvPwmCount; i++) if (srvPwmPins[i] == STEER_PIN) idx = i;
  if (idx < 0) { Monitor.println("D3 is not a hardware PWM pin. Stop."); return; }
  analogWrite(STEER_PIN, 0);
  int r = setPulse(1500);
  Monitor.print("servo_sweep start, result=");
  Monitor.print(r);
  Monitor.println(CONTINUOUS ? "  mode=CONTINUOUS (spin)" : "  mode=POSITION (small sweep around center)");
}

void loop() {
  if (idx < 0) return;
  uint32_t now = millis();
#if CONTINUOUS
  // 3 s each: spin one way, stop, spin the other way, stop
  static const int speeds[4] = {1800, 1500, 1200, 1500};
  if (now - phaseStartMs >= 3000) { phaseStartMs = now; phase = (phase + 1) % 4; }
  us = speeds[phase];
  setPulse(us);
#else
  if (now - lastStepMs >= 20) {      // 10 us per 20 ms = 2000 us in 4 s
    lastStepMs = now;
    us += dir * STEP_US;
    if (us >= CENTER_US + RANGE_US) { us = CENTER_US + RANGE_US; dir = -1; }
    if (us <= CENTER_US - RANGE_US) { us = CENTER_US - RANGE_US; dir = 1; }
    setPulse(us);
  }
#endif
  if (now - lastPrintMs >= 500) {
    lastPrintMs = now;
    Monitor.print("pulse us=");
    Monitor.println(us);
  }
}
