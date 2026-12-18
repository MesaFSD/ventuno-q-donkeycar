// servo_limits: find the steering servo's center, full-left and full-right pulse widths.
// HARDWARE PWM on D3 (50 Hz). Never touches D5. Wheels off the ground.
// Wiring: servo white -> D3, servo red -> bench +6 V, servo black -> bench minus, bench minus -> Ventuno GND.
//
// Type in the Serial Monitor, then Enter:
//   +   move 10 us one way        -   move 10 us the other way
//   ++  move 50 us                --  move 50 us
//   1500   go straight to a value (1000..2000)
//   ml  mark FULL LEFT here       mr  mark FULL RIGHT here      mc  mark CENTER (wheels straight) here
//   p   print the results         c   go back to center
// Move in small steps toward each end. Stop the moment the servo buzzes or strains, step back a little,
// then mark. Buzzing at the end = pushing against the steering stop.
#include <Arduino_RouterBridge.h>
#include <zephyr/drivers/pwm.h>

#define STEER_PIN D3
#define PERIOD_US 20000
#define MIN_US 1000         // hard safety clamp for this test
#define MAX_US 2000
#define MARGIN_US 20        // suggested limits are pulled in by this much from your marks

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
int markLeft = 0, markRight = 0, markCenter = 0;   // 0 = not marked yet
char buf[12];
uint8_t len = 0;
uint32_t lastReadMs = 0, lastPrintMs = 0;

int setPulse(int pulseUs) {
  if (idx < 0) return -1;
  return pwm_set(srvPwm[idx].dev, srvPwm[idx].channel, PWM_USEC(PERIOD_US), PWM_USEC(pulseUs),
                 srvPwm[idx].flags);
}

void go(int v) {
  if (v < MIN_US) v = MIN_US;
  if (v > MAX_US) v = MAX_US;
  us = v;
  int r = setPulse(us);
  Monitor.print("now at ");
  Monitor.print(us);
  Monitor.print(" us");
  if (r != 0) { Monitor.print("  PWM ERROR "); Monitor.print(r); }
  if (us == MIN_US || us == MAX_US) Monitor.print("  (test limit reached)");
  Monitor.println("");
}

void printOne(const char* name, int v) {
  Monitor.print(name);
  if (v) Monitor.println(v); else Monitor.println("not marked");
}

void report() {
  Monitor.println("---- results ----");
  printOne("FULL LEFT  marked at: ", markLeft);
  printOne("CENTER     marked at: ", markCenter);
  printOne("FULL RIGHT marked at: ", markRight);
  if (markLeft && markRight) {
    // pull each end in by MARGIN_US, toward the center
    int sl = markLeft + (markLeft < markRight ? MARGIN_US : -MARGIN_US);
    int sr = markRight + (markRight > markLeft ? -MARGIN_US : MARGIN_US);
    int c = markCenter ? markCenter : (markLeft + markRight) / 2;
    Monitor.println("Suggested values for drive_fsd (ends pulled in by 20 us so it never strains):");
    Monitor.print("  STEER_LEFT_US   "); Monitor.println(sl);
    Monitor.print("  STEER_CENTER_US "); Monitor.println(c);
    Monitor.print("  STEER_RIGHT_US  "); Monitor.println(sr);
    if (markLeft > markRight) Monitor.println("  Note: LEFT is the HIGHER number on this car (that's fine).");
    Monitor.println("Send these 3 numbers to whoever updates the code.");
  } else {
    Monitor.println("Mark both ml and mr to get suggested values.");
  }
  Monitor.println("-----------------");
}

void handle(const char* s) {
  if (!strcmp(s, "+")) go(us + 10);
  else if (!strcmp(s, "-")) go(us - 10);
  else if (!strcmp(s, "++")) go(us + 50);
  else if (!strcmp(s, "--")) go(us - 50);
  else if (!strcmp(s, "c")) go(markCenter ? markCenter : 1500);
  else if (!strcmp(s, "ml")) { markLeft = us; Monitor.print("FULL LEFT marked at "); Monitor.println(us); }
  else if (!strcmp(s, "mr")) { markRight = us; Monitor.print("FULL RIGHT marked at "); Monitor.println(us); }
  else if (!strcmp(s, "mc")) { markCenter = us; Monitor.print("CENTER marked at "); Monitor.println(us); }
  else if (!strcmp(s, "p")) report();
  else {
    int v = atoi(s);
    if (v > 0) go(v);
    else Monitor.println("commands: + - ++ -- 1500 ml mr mc p c");
  }
}

void setup() {
  Monitor.begin();
  delay(500);
  for (int i = 0; i < srvPwmCount; i++) if (srvPwmPins[i] == STEER_PIN) idx = i;
  if (idx < 0) { Monitor.println("D3 is not a hardware PWM pin. Stop."); return; }
  analogWrite(STEER_PIN, 0);
  go(1500);
  Monitor.println("servo_limits ready. Commands: + - ++ -- 1500 ml mr mc p c  (press Enter after each)");
}

void loop() {
  if (idx < 0) return;
  uint32_t now = millis();
  if (now - lastReadMs >= 50) {
    lastReadMs = now;
    while (Monitor.available() > 0) {
      char ch = (char)Monitor.read();
      if (ch == '\n' || ch == '\r') {
        if (len > 0) { buf[len] = 0; handle(buf); len = 0; }
      } else if (ch != ' ' && len < sizeof(buf) - 1) {
        buf[len++] = ch;
      }
    }
  }
  if (now - lastPrintMs >= 5000) {
    lastPrintMs = now;
    Monitor.print("at "); Monitor.print(us);
    Monitor.print(" us | marks L="); Monitor.print(markLeft);
    Monitor.print(" C="); Monitor.print(markCenter);
    Monitor.print(" R="); Monitor.println(markRight);
  }
}
