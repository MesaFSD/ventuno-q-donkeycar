// servo_pwm: steering servo test using the chip's HARDWARE PWM timer (no software timing).
// Type a pulse width (1000-2000) in the Serial Monitor + Enter. c = center (1500).
// Type i to flip the signal (if it comes out upside down: mostly high instead of mostly low).
// DOES NOT TOUCH D5. Unplug the ESC signal wire from D5 before running. Wheels off the ground.
// Wiring: servo white -> D3, servo black -> GND, servo red -> ESC red (ESC on, for 6 V).
// The Serial Monitor prints whether hardware PWM started and which period it uses.
#include <Arduino_RouterBridge.h>
#include <zephyr/drivers/pwm.h>

#define STEER_PIN D3
#define MIN_US 1000
#define MAX_US 2000

// Same tables the Arduino core builds for analogWrite(), from the board's devicetree.
#define SRV_PWM_SPEC(n, p, i) PWM_DT_SPEC_GET_BY_IDX(n, i),
#define SRV_PWM_PIN(n, p, i)                                                              \
  DIGITAL_PIN_GPIOS_FIND_PIN(DT_REG_ADDR(DT_PHANDLE_BY_IDX(DT_PATH(zephyr_user), p, i)), \
                             DT_PHA_BY_IDX(DT_PATH(zephyr_user), p, i, pin)),
static const struct pwm_dt_spec srvPwm[] = {
  DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwms, SRV_PWM_SPEC)};
static const pin_size_t srvPwmPins[] = {
  DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwm_pin_gpios, SRV_PWM_PIN)};
const int srvPwmCount = sizeof(srvPwm) / sizeof(srvPwm[0]);

int steerIdx = -1;
uint32_t periodUs = 20000;   // 50 Hz. Falls back to shorter periods if the timer cannot do 20 ms.
int us = 1500;
char buf[8];
uint8_t len = 0;
uint32_t lastReadMs = 0, lastPrintMs = 0;
int lastErr = 0;
bool flip = false;   // true = invert the output polarity

int findIdx(pin_size_t pin) {
  for (int i = 0; i < srvPwmCount; i++) if (srvPwmPins[i] == pin) return i;
  return -1;
}

int setPulse(int idx, uint32_t pulseUs) {
  if (idx < 0) return -1;
  pwm_flags_t f = srvPwm[idx].flags;
  if (flip) f ^= PWM_POLARITY_INVERTED;
  return pwm_set(srvPwm[idx].dev, srvPwm[idx].channel, PWM_USEC(periodUs), PWM_USEC(pulseUs), f);
}

void apply(const char* s) {
  if (s[0] == 'i' || s[0] == 'I') {
    flip = !flip;
    Monitor.print("signal flipped: ");
    Monitor.println(flip ? "INVERTED" : "normal");
  }
  else if (s[0] == 'c' || s[0] == 'C') us = 1500;
  else {
    int v = atoi(s);
    if (v == 0) { Monitor.println("type a number 1000-2000, or c"); return; }
    if (v < MIN_US) v = MIN_US;
    if (v > MAX_US) v = MAX_US;
    us = v;
  }
  lastErr = setPulse(steerIdx, us);
  Monitor.print("steering set to ");
  Monitor.print(us);
  Monitor.print("  result=");
  Monitor.println(lastErr);   // 0 = ok
}

void setup() {
  Monitor.begin();
  delay(500);
  steerIdx = findIdx(STEER_PIN);
  Monitor.print("PWM channels on this board: ");
  Monitor.println(srvPwmCount);
  Monitor.print("D3 index: "); Monitor.println(steerIdx);
  if (steerIdx < 0) { Monitor.println("D3 is not a hardware PWM pin here. Stop."); return; }

  // Let the core put the pin in PWM mode first, then change the period.
  analogWrite(STEER_PIN, 0);

  const uint32_t tryPeriods[4] = {20000, 10000, 5000, 3000};
  for (int k = 0; k < 4; k++) {
    periodUs = tryPeriods[k];
    lastErr = setPulse(steerIdx, 1500);
    if (lastErr == 0) break;
  }
  Monitor.print("hardware PWM start: result=");
  Monitor.print(lastErr);
  Monitor.print("  period us=");
  Monitor.println(periodUs);
  Monitor.println("Type 1000-2000 and Enter. c = center.");
}

void loop() {
  uint32_t now = millis();
  if (now - lastReadMs >= 50) {
    lastReadMs = now;
    while (Monitor.available() > 0) {
      char c = (char)Monitor.read();
      if (c == '\n' || c == '\r') {
        if (len > 0) { buf[len] = 0; apply(buf); len = 0; }
      } else if (len < sizeof(buf) - 1) {
        buf[len++] = c;
      }
    }
  }
  if (now - lastPrintMs >= 3000) {
    lastPrintMs = now;
    Monitor.print("steering us="); Monitor.print(us);
    Monitor.print("  period us="); Monitor.print(periodUs);
    Monitor.print("  flip="); Monitor.print(flip ? "INVERTED" : "normal");
    Monitor.print("  last result="); Monitor.println(lastErr);
  }
}
