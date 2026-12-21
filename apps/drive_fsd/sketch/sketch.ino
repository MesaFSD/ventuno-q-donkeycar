// drive_fsd: STM32 firmware for the Ventuno Q donkey car.
// RP3 (CRSF) in, steering servo + ESC out. Two modes:
//   MANUAL: right stick drives (up = forward, down = reverse, left/right = steer).
//   AUTO:   Linux sends steering/throttle over the Bridge ("auto_cmd").
// Safety, in order of priority:
//   1. Boot hold: neutral for BOOT_HOLD_MS after power-up.
//   2. Radio link lost -> neutral + disarmed (in BOTH modes). Radio is the deadman.
//   3. Arm switch low -> neutral + disarmed instantly.
//   4. Arming needs: switch seen low first, then high, throttle centered, MANUAL mode.
//   5. AUTO: any stick movement overrides the computer (manual takes over).
//   6. AUTO: no fresh command from Linux for AUTO_CMD_TIMEOUT_MS -> neutral.
//   7. AUTO has its own lower throttle caps.
//   8. KILL (dashboard button, via Linux "kill"): neutral + disarmed at once, LATCHED here on
//      the STM32. Clears only after kill messages stop AND the arm switch is put low.
//      Then arm again as usual. Software kill over Wi-Fi: NOT a replacement for a hardware E-stop.
// All settings to check on Friday are in the CONFIG block.
#include <Arduino_RouterBridge.h>
#include <zephyr/drivers/pwm.h>

// ===================== CONFIG (edit on Friday) =====================
// 2: no hardware needed, fake radio frames go straight into the parser (bench demo)
// 1: jumper D1 to D0, fake frames go out the serial port and come back
// 0: real use, RP3 TX wire goes to D0
#ifndef TEST_LOOPBACK
#define TEST_LOOPBACK 0
#endif
#define CRSF_BAUD 420000        // ELRS default. Match the RP3 setting.
#define STEER_CH 0              // right stick left/right (channel 1)   CHECK FRIDAY
#define THR_CH 1                // right stick up/down (channel 2)      CHECK FRIDAY
#define ARM_CH 4                // switch SA = channel 5. High = armed. CHECK FRIDAY
#define MODE_CH 5               // switch SB = channel 6. High = AUTO.  CHECK FRIDAY
#define STEER_PIN D3            // steering servo signal                CHECK FRIDAY
#define ESC_PIN D5              // ESC signal                           CHECK FRIDAY
#define STEER_INVERT 0          // 1 flips left/right
#define THR_INVERT 0            // 1 flips forward/reverse
#define FWD_CAP_PCT 100         // MANUAL max forward throttle, percent of full (full stick = full ESC)
#define REV_CAP_PCT 20          // MANUAL max reverse throttle, percent of full
#define THR_CURVE_LIN_PCT 10    // MANUAL throttle curve: this much is linear, the rest is squared (soft low end)
#define THR_RAMP_PCT_PER_S 150  // MANUAL: throttle may rise at most this fast (percent of full per second). Release is instant.
#define AUTO_FWD_CAP_PCT 15     // AUTO max forward throttle. Start low.
#define AUTO_REV_CAP_PCT 0      // AUTO reverse. 0 = computer can never reverse.
// Steering limits for the goBILDA servo, measured Dec 18 with stm32/servo_limits (20 us margin at each end).
// Re-measure if the servo horn or steering linkage is moved. Left is the LOWER number on this car.
#define STEER_LEFT_US 1290      // full left (stick full left)
#define STEER_CENTER_US 1470    // wheels straight
#define STEER_RIGHT_US 1710     // full right (stick full right)
#define ESC_RANGE_US 500        // full stick = 1500 +/- this (before caps)
#define NEUTRAL_US 1500
#define BOOT_HOLD_MS 3000       // outputs held neutral this long after power-up
#define LINK_TIMEOUT_MS 200     // no radio frame for this long = failsafe
#define AUTO_CMD_TIMEOUT_MS 200 // no Linux command for this long = neutral (auto)
#define DEADZONE_PCT 5          // stick movement under this = 0
#define OVERRIDE_PCT 15         // in AUTO, stick beyond this = manual takes over
#define STATUS_MS 100           // how often status goes to Linux
#define KILL_HOLD_MS 500        // kill stays "active" this long after the last kill message
// ====================================================================

#define CRSF_SYNC 0xC8
#define CRSF_TYPE_RC 0x16

enum { ST_BOOT, ST_DISARMED, ST_ARMED };
enum { SRC_NONE, SRC_MANUAL, SRC_AUTO, SRC_AUTO_STALE };  // who is driving right now

// ---- Steering: HARDWARE PWM on D3 (Zephyr pwm_set, 50 Hz) ----
// Same PWM table the Arduino core builds for analogWrite(). Verified on D3 on Dec 11/18.
#define SRV_PWM_SPEC(n, p, i) PWM_DT_SPEC_GET_BY_IDX(n, i),
#define SRV_PWM_PIN(n, p, i)                                                              \
  DIGITAL_PIN_GPIOS_FIND_PIN(DT_REG_ADDR(DT_PHANDLE_BY_IDX(DT_PATH(zephyr_user), p, i)), \
                             DT_PHA_BY_IDX(DT_PATH(zephyr_user), p, i, pin)),
static const struct pwm_dt_spec srvPwm[] = {
  DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwms, SRV_PWM_SPEC)};
static const pin_size_t srvPwmPins[] = {
  DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwm_pin_gpios, SRV_PWM_PIN)};
const int srvPwmCount = sizeof(srvPwm) / sizeof(srvPwm[0]);
int steerPwmIdx = -1;
int steerPwmErr = 0;
int steerPwmLastUs = -1;
#define STEER_MIN_US (STEER_LEFT_US < STEER_RIGHT_US ? STEER_LEFT_US : STEER_RIGHT_US)
#define STEER_MAX_US (STEER_LEFT_US < STEER_RIGHT_US ? STEER_RIGHT_US : STEER_LEFT_US)

int clampSteerUs(int u) {
  if (u < STEER_MIN_US) u = STEER_MIN_US;
  if (u > STEER_MAX_US) u = STEER_MAX_US;
  return u;
}

void steerPwmSet(int u) {
  u = clampSteerUs(u);
  if (steerPwmIdx < 0 || u == steerPwmLastUs) return;
  steerPwmErr = pwm_set(srvPwm[steerPwmIdx].dev, srvPwm[steerPwmIdx].channel, PWM_USEC(20000),
                        PWM_USEC(u), srvPwm[steerPwmIdx].flags);
  steerPwmLastUs = u;
}

void steerPwmBegin() {
  for (int i = 0; i < srvPwmCount; i++) if (srvPwmPins[i] == STEER_PIN) steerPwmIdx = i;
  if (steerPwmIdx < 0) return;
  analogWrite(STEER_PIN, 0);     // let the core put the pin in PWM mode, then set our period
  steerPwmSet(STEER_CENTER_US);
}

// stick % (-100 left .. +100 right) -> pulse, each side scaled to its own measured limit
int steerPctToUs(int pct) {
  if (pct > 100) pct = 100;
  if (pct < -100) pct = -100;
  int u = (pct >= 0) ? STEER_CENTER_US + pct * (STEER_RIGHT_US - STEER_CENTER_US) / 100
                     : STEER_CENTER_US + pct * (STEER_CENTER_US - STEER_LEFT_US) / 100;
  return clampSteerUs(u);
}

// ---- ESC: software pulses on D5 (unchanged method) ----
// Moves to hardware PWM only after the D5 check (multimeter ~0.25 V at 1500 us, motor unplugged).
// Once every PULSE_PERIOD_MS, emitPulses() raises the ESC pin and drops it after its width,
// counting calibrated loop turns with interrupts paused (max 2 ms). Clamped to 1000..2000 us.
#define PULSE_PERIOD_MS 20
#define PULSE_MIN_US 1000
#define PULSE_MAX_US 2000

class ServoOut {
 public:
  int pin = -1;
  int us = NEUTRAL_US;
  void attach(int p) { pin = p; pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  void writeMicroseconds(int u) {
    if (u < PULSE_MIN_US) u = PULSE_MIN_US;
    if (u > PULSE_MAX_US) u = PULSE_MAX_US;
    us = u;
  }
};

ServoOut escServo;
uint32_t lastPulseMs = 0;

// At startup we measure how many empty loop turns take 1 us (interrupts on, best of 5 runs).
float spinPerUs = 100.0f;

static void spin(uint32_t n) {
  for (volatile uint32_t i = 0; i < n; i++) {}
}

void calibrateSpin() {
  uint32_t n = 10000;
  uint32_t dt = 0;
  while (true) {
    uint32_t t = micros();
    spin(n);
    dt = micros() - t;
    if (dt >= 20000) break;           // long enough to measure well
    if (n >= (1UL << 30)) return;     // could not measure, keep default
    n *= 2;
  }
  uint32_t best = dt;
  for (int k = 0; k < 4; k++) {       // best of 5: other threads only make it slower
    uint32_t t = micros();
    spin(n);
    uint32_t d = micros() - t;
    if (d < best) best = d;
  }
  spinPerUs = (float)n / (float)best;
}

void emitPulses(uint32_t nowMs) {
  if (nowMs - lastPulseMs < PULSE_PERIOD_MS) return;
  lastPulseMs = nowMs;
  uint32_t n = (uint32_t)(escServo.us * spinPerUs);
  noInterrupts();
  digitalWrite(escServo.pin, HIGH);
  spin(n);
  digitalWrite(escServo.pin, LOW);
  interrupts();
}

uint16_t ch[16];
uint32_t frames = 0;
uint32_t badCrc = 0;
uint32_t lastFrameMs = 0;
uint32_t lastTxMs = 0;
uint32_t lastPrintMs = 0;
uint32_t lastStatusMs = 0;

uint8_t state = ST_BOOT;
uint8_t source = SRC_NONE;
bool sawArmLow = false;
int steerUs = STEER_CENTER_US;
int escUs = NEUTRAL_US;

// Written by the Bridge thread, read by loop(). Steering and throttle are packed
// in one 32-bit word so loop() never sees half of one command and half of another.
volatile uint32_t autoPacked = (1000u << 16) | 1000u;  // both 0 (offset by 1000)
volatile uint32_t autoCmdMs = 0;
volatile uint32_t autoCmdCount = 0;
volatile uint32_t killMs = 0;
volatile uint32_t killCount = 0;
bool killLatched = false;

// Bridge handler for the dashboard kill button. Store only.
void killCmd() {
  killMs = millis();
  killCount = killCount + 1;
}

// Bridge handler. Runs in the Bridge thread: only store values here, nothing else.
void autoCmd(int32_t steerPct, int32_t thrPct) {
  if (steerPct > 100) steerPct = 100;
  if (steerPct < -100) steerPct = -100;
  if (thrPct > 100) thrPct = 100;
  if (thrPct < -100) thrPct = -100;
  autoPacked = ((uint32_t)(steerPct + 1000) << 16) | (uint32_t)(thrPct + 1000);
  autoCmdMs = millis();
  autoCmdCount = autoCmdCount + 1;
}

enum { WAIT_SYNC, WAIT_LEN, WAIT_BODY };
uint8_t rxState = WAIT_SYNC;
uint8_t rxBuf[64];
uint8_t rxLen = 0;
uint8_t rxPos = 0;

uint8_t crc8(const uint8_t* d, uint8_t n) {
  uint8_t c = 0;
  while (n--) {
    c ^= *d++;
    for (uint8_t i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0xD5) : (uint8_t)(c << 1);
  }
  return c;
}

bool handleBody(const uint8_t* body, uint8_t len) {
  if (crc8(body, len - 1) != body[len - 1]) { badCrc++; return false; }
  if (body[0] != CRSF_TYPE_RC || len != 24) return false;
  const uint8_t* p = body + 1;
  uint32_t bits = 0;
  uint8_t nb = 0, idx = 0;
  for (uint8_t i = 0; i < 22; i++) {
    bits |= (uint32_t)p[i] << nb;
    nb += 8;
    while (nb >= 11 && idx < 16) {
      ch[idx++] = bits & 0x7FF;
      bits >>= 11;
      nb -= 11;
    }
  }
  return true;
}

bool feedByte(uint8_t b) {
  switch (rxState) {
    case WAIT_SYNC:
      if (b == CRSF_SYNC) rxState = WAIT_LEN;
      break;
    case WAIT_LEN:
      if (b >= 2 && b <= 62) { rxLen = b; rxPos = 0; rxState = WAIT_BODY; }
      else rxState = (b == CRSF_SYNC) ? WAIT_LEN : WAIT_SYNC;
      break;
    case WAIT_BODY:
      rxBuf[rxPos++] = b;
      if (rxPos >= rxLen) {
        rxState = WAIT_SYNC;
        return handleBody(rxBuf, rxLen);
      }
      break;
  }
  return false;
}

int stickPct(uint16_t v) {
  int x = ((int)v - 992) * 100 / 819;
  if (x > 100) x = 100;
  if (x < -100) x = -100;
  if (x < DEADZONE_PCT && x > -DEADZONE_PCT) x = 0;
  return x;
}

// Fake radio for the bench demo (20 s cycle):
//  0-5 s  arm switch low (disarmed)
//  5-9 s  armed, MANUAL, sticks move
//  9-15 s armed, AUTO, sticks centered (Linux drives, if main.py is running)
// 15-20 s arm switch low again
void sendFakeFrame(uint32_t now) {
  static const uint16_t thrSteps[4] = {992, 1811, 992, 172};
  uint32_t t = now % 20000;
  uint16_t c[16];
  for (uint8_t i = 0; i < 16; i++) c[i] = 992;
  bool armed = (t >= 5000 && t < 15000);
  bool autoOn = (t >= 9000 && t < 15000);
  c[ARM_CH] = armed ? 1811 : 172;
  c[MODE_CH] = autoOn ? 1811 : 172;
  if (!autoOn && t >= 5500) {   // first 0.5 s after arming: sticks centered so it can arm
    c[STEER_CH] = 172 + (now / 5) % 1640;
    c[THR_CH] = thrSteps[(now / 1000) % 4];
  }
  uint8_t out[26];
  out[0] = CRSF_SYNC;
  out[1] = 24;
  out[2] = CRSF_TYPE_RC;
  uint32_t bits = 0;
  uint8_t nb = 0, o = 3;
  for (uint8_t i = 0; i < 16; i++) {
    bits |= (uint32_t)c[i] << nb;
    nb += 11;
    while (nb >= 8) { out[o++] = bits & 0xFF; bits >>= 8; nb -= 8; }
  }
  out[25] = crc8(out + 2, 23);
#if TEST_LOOPBACK == 2
  for (uint8_t i = 0; i < 26; i++) {
    if (feedByte(out[i])) { lastFrameMs = now; frames++; }
  }
#else
  Serial1.write(out, 26);
#endif
}

// BOOT -> DISARMED -> ARMED. Link loss or arm switch low = DISARMED.
// To arm: link ok, switch seen LOW first, then HIGH, throttle centered, MANUAL mode.
void updateKill(uint32_t now, bool armHigh) {
  uint32_t km = killMs;
  bool active = (killCount > 0) && (int32_t)(now - km) < KILL_HOLD_MS;
  if (active) killLatched = true;
  else if (killLatched && !armHigh) killLatched = false;   // radio operator acknowledged
}

void updateState(uint32_t now, bool linkOk, int thrPct, bool armHigh, bool modeAuto) {
  if (state == ST_BOOT && now >= BOOT_HOLD_MS) state = ST_DISARMED;
  if (killLatched) { if (state != ST_BOOT) state = ST_DISARMED; sawArmLow = false; return; }
  if (state == ST_BOOT) { sawArmLow = false; return; }
  if (!linkOk) { state = ST_DISARMED; sawArmLow = false; return; }
  if (!armHigh) { state = ST_DISARMED; sawArmLow = true; return; }
  if (state == ST_ARMED) return;
  if (sawArmLow && thrPct == 0 && !modeAuto) state = ST_ARMED;
}

int clampPct(int v, int fwdCap, int revCap) {
  if (v > fwdCap) v = fwdCap;
  if (v < -revCap) v = -revCap;
  return v;
}

// MANUAL throttle shaping, in tenths of a percent of full.
// Stick (after the dead zone) goes through a curve that is gentle near center and reaches
// the full cap at full stick, then the cap for that direction is applied.
int32_t shapeThrottle10(int thrPct) {
  int m = thrPct < 0 ? -thrPct : thrPct;
  if (m == 0) return 0;
  int u = (m - DEADZONE_PCT) * 100 / (100 - DEADZONE_PCT);   // 0..100 above the dead zone
  if (u < 0) u = 0;
  int32_t f10 = ((int32_t)THR_CURVE_LIN_PCT * u * 10 + (int32_t)(100 - THR_CURVE_LIN_PCT) * u * u / 10) / 100;  // 0..1000
  int32_t t10 = f10 * (thrPct > 0 ? FWD_CAP_PCT : REV_CAP_PCT) / 100;
  return thrPct > 0 ? t10 : -t10;
}

// Limits how fast MANUAL throttle can rise. Falling toward zero is instant.
// Reset to 0 on every neutral/failsafe/AUTO loop so a new drive always starts from rest.
static int32_t rampT10 = 0;
static uint32_t rampMs = 0;
static int32_t rampAcc = 0;   // leftover fraction so the rate stays exact at any loop speed
int32_t rampThrottle10(int32_t target10, uint32_t now) {
  int32_t mag = target10 < 0 ? -target10 : target10;
  int32_t cur = rampT10 < 0 ? -rampT10 : rampT10;
  bool sameSide = (rampT10 == 0) || ((target10 < 0) == (rampT10 < 0));
  if (!sameSide) cur = 0;
  int32_t dt = (int32_t)(now - rampMs);
  rampMs = now;
  if (dt < 0 || dt > 100) dt = 100;
  if (mag <= cur) {
    cur = mag;
    rampAcc = 0;
  } else {
    rampAcc += (int32_t)THR_RAMP_PCT_PER_S * dt;   // (percent per s) x ms = hundredths of a tenth-percent
    int32_t step = rampAcc / 100;                  // tenths of a percent
    rampAcc -= step * 100;
    cur += step;
    if (cur > mag) cur = mag;
  }
  rampT10 = target10 < 0 ? -cur : cur;
  return rampT10;
}

void computeOutputs(uint32_t now, bool linkOk, int steerPct, int thrPct, bool modeAuto) {
  steerUs = STEER_CENTER_US;
  escUs = NEUTRAL_US;
  source = SRC_NONE;
  if (killLatched || state != ST_ARMED || !linkOk) { rampT10 = 0; rampAcc = 0; rampMs = now; return; }

  bool override = (steerPct > OVERRIDE_PCT || steerPct < -OVERRIDE_PCT ||
                   thrPct > OVERRIDE_PCT || thrPct < -OVERRIDE_PCT);
  int s;
  int32_t t10;
  if (!modeAuto || override) {
    source = SRC_MANUAL;
    s = steerPct;
    t10 = rampThrottle10(shapeThrottle10(thrPct), now);
  } else {
    uint32_t cmdMs = autoCmdMs;          // copy once, then compare
    uint32_t packed = autoPacked;
    int32_t age = (int32_t)(now - cmdMs);
    bool fresh = (autoCmdCount > 0) && age < AUTO_CMD_TIMEOUT_MS;  // age < 0 counts as fresh
    if (!fresh) { source = SRC_AUTO_STALE; rampT10 = 0; rampAcc = 0; rampMs = now; return; }
    source = SRC_AUTO;
    s = (int)(packed >> 16) - 1000;
    t10 = (int32_t)clampPct((int)(packed & 0xFFFF) - 1000, AUTO_FWD_CAP_PCT, AUTO_REV_CAP_PCT) * 10;
    rampT10 = 0; rampAcc = 0; rampMs = now;
  }
  if (STEER_INVERT) s = -s;
  if (THR_INVERT) t10 = -t10;
  steerUs = steerPctToUs(s);
  escUs = NEUTRAL_US + t10 * ESC_RANGE_US / 1000;
}

const char* stateName() {
  if (killLatched) return "KILLED  ";
  if (state == ST_BOOT) return "BOOT    ";
  if (state == ST_ARMED) return "ARMED   ";
  return "DISARMED";
}

const char* sourceName() {
  switch (source) {
    case SRC_MANUAL: return "MANUAL";
    case SRC_AUTO: return "AUTO";
    case SRC_AUTO_STALE: return "AUTO-NO-CMD";
    default: return "-";
  }
}

void setup() {
  // Safe outputs first, before anything else
  steerPwmBegin();                 // steering straight (hardware PWM)
  escServo.attach(ESC_PIN);
  escServo.writeMicroseconds(NEUTRAL_US);
  Bridge.begin();
  Bridge.provide("auto_cmd", autoCmd);
  Bridge.provide("kill", killCmd);
  Monitor.begin();
  calibrateSpin();
  Monitor.print("loop turns per us: ");
  Monitor.println(spinPerUs);
  if (steerPwmIdx < 0) Monitor.println("ERROR: D3 is not a hardware PWM pin, steering disabled");
  else { Monitor.print("steering hardware PWM ok, result="); Monitor.println(steerPwmErr); }
  Serial1.begin(CRSF_BAUD);
  Monitor.println("drive_fsd started, holding neutral");
}

void loop() {
  uint32_t now = millis();
#if TEST_LOOPBACK
  if (now - lastTxMs >= 20) { lastTxMs = now; sendFakeFrame(now); }
#endif
  while (Serial1.available()) {
    if (feedByte((uint8_t)Serial1.read())) { lastFrameMs = now; frames++; }
  }
  bool linkOk = (frames > 0) && ((now - lastFrameMs) < LINK_TIMEOUT_MS);
  int steerPct = linkOk ? stickPct(ch[STEER_CH]) : 0;
  int thrPct = linkOk ? stickPct(ch[THR_CH]) : 0;
  bool armHigh = linkOk && ch[ARM_CH] > 1500;
  bool modeAuto = linkOk && ch[MODE_CH] > 1500;

  updateKill(now, armHigh);
  updateState(now, linkOk, thrPct, armHigh, modeAuto);
  computeOutputs(now, linkOk, steerPct, thrPct, modeAuto);
  steerPwmSet(steerUs);
  escServo.writeMicroseconds(escUs);
  emitPulses(now);

  if (now - lastStatusMs >= STATUS_MS) {
    lastStatusMs = now;
    // To Linux: state (0 boot,1 disarmed,2 armed), source (0 none,1 manual,2 auto,3 auto no cmd),
    // link ok, steering us, ESC us, mode switch AUTO, arm switch high, stick steer %, stick throttle %, kill latched
    Bridge.notify("drive_status", (int32_t)state, (int32_t)source, linkOk, (int32_t)steerUs, (int32_t)escUs,
                  modeAuto, armHigh, (int32_t)steerPct, (int32_t)thrPct, killLatched);
  }

  if (now - lastPrintMs >= 250) {
    lastPrintMs = now;
    Monitor.print(stateName());
    Monitor.print(linkOk ? " link=OK   " : " link=LOST ");
    Monitor.print(modeAuto ? "mode=AUTO   " : "mode=MANUAL ");
    Monitor.print("src=");
    Monitor.print(sourceName());
    Monitor.print(" servo_us=");
    Monitor.print(steerUs);
    Monitor.print(" esc_us=");
    Monitor.println(escUs);
  }
}
