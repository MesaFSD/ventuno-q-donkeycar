// Sketch 2: manual drive. RP3 (CRSF) in, steering servo + ESC out.
// Safety: boot hold, arming switch, failsafe on link loss, throttle caps.
// All settings you may need to change are in the CONFIG block below.
#include <Arduino_RouterBridge.h>

// ===================== CONFIG (edit on Friday) =====================
// 2: no hardware needed, fake frames go straight into the parser (bench demo)
// 1: jumper D1 to D0, fake frames go out the serial port and come back
// 0: real use, RP3 TX wire goes to D0
#ifndef TEST_LOOPBACK
#define TEST_LOOPBACK 2
#endif
#define CRSF_BAUD 420000        // ELRS default. Match the RP3 setting.
#define STEER_CH 0              // right stick left/right (channel 1)
#define THR_CH 1                // right stick up/down (channel 2)
#define ARM_CH 4                // switch SA = channel 5. High = armed.
#define STEER_PIN D3            // steering servo signal
#define ESC_PIN D5              // ESC signal
#define STEER_INVERT 0          // 1 flips left/right
#define THR_INVERT 0            // 1 flips forward/reverse
#define FWD_CAP_PCT 30          // max forward throttle, percent of full
#define REV_CAP_PCT 20          // max reverse throttle, percent of full
#define STEER_RANGE_US 400      // steering moves +/- this from 1500. Keep small until limits are known.
#define ESC_RANGE_US 500        // full stick = 1500 +/- this (before caps)
#define NEUTRAL_US 1500
#define BOOT_HOLD_MS 3000       // ESC gets neutral this long after power-up
#define LINK_TIMEOUT_MS 200     // no frame for this long = failsafe
#define DEADZONE_PCT 5
// ====================================================================

#define CRSF_SYNC 0xC8
#define CRSF_TYPE_RC 0x16

enum { ST_BOOT, ST_DISARMED, ST_ARMED };

// The Servo library does not build on the Ventuno Q (needs a devicetree node it lacks).
// BENCH-ONLY stand-in: software pulses made in loop(). Good for the demo, too jittery
// for real driving. Friday: replace with hardware PWM once the pins/timers are known.
class PulseOut {
 public:
  int pin = -1;
  int us = 1500;
  void attach(int p) { pin = p; pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  void writeMicroseconds(int u) { us = u; }
  void tick(uint32_t nowUs) {
    if (pin < 0) return;
    digitalWrite(pin, (nowUs % 20000UL) < (uint32_t)us ? HIGH : LOW);
  }
};

PulseOut steerServo;
PulseOut escServo;

uint16_t ch[16];
uint32_t frames = 0;
uint32_t badCrc = 0;
uint32_t lastFrameMs = 0;
uint32_t lastTxMs = 0;
uint32_t lastPrintMs = 0;

uint8_t state = ST_BOOT;
bool sawArmLow = false;
int steerUs = NEUTRAL_US;
int escUs = NEUTRAL_US;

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

void sendFakeFrame(uint32_t now) {
  static const uint16_t thrSteps[4] = {992, 1811, 992, 172};
  uint16_t c[16];
  for (uint8_t i = 0; i < 16; i++) c[i] = 992;
  c[STEER_CH] = 172 + (now / 5) % 1640;
  c[THR_CH] = thrSteps[(now / 2000) % 4];
  c[ARM_CH] = ((now % 20000) >= 5000 && (now % 20000) < 15000) ? 1811 : 172;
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

// Decide state: BOOT -> DISARMED -> ARMED. Any link loss or arm switch low = DISARMED.
// To arm: link ok, switch seen LOW first, then HIGH, with throttle centered.
void updateState(uint32_t now, bool linkOk, int thrPct, bool armHigh) {
  if (state == ST_BOOT && now >= BOOT_HOLD_MS) state = ST_DISARMED;
  if (state == ST_BOOT) { sawArmLow = false; return; }
  if (!linkOk) { state = ST_DISARMED; sawArmLow = false; return; }
  if (!armHigh) { state = ST_DISARMED; sawArmLow = true; return; }
  if (state == ST_ARMED) return;
  if (sawArmLow && thrPct == 0) state = ST_ARMED;
}

void computeOutputs(bool linkOk, int steerPct, int thrPct) {
  steerUs = NEUTRAL_US;
  escUs = NEUTRAL_US;
  if (state != ST_ARMED || !linkOk) return;
  if (STEER_INVERT) steerPct = -steerPct;
  if (THR_INVERT) thrPct = -thrPct;
  if (thrPct > FWD_CAP_PCT) thrPct = FWD_CAP_PCT;
  if (thrPct < -REV_CAP_PCT) thrPct = -REV_CAP_PCT;
  steerUs = NEUTRAL_US + steerPct * STEER_RANGE_US / 100;
  escUs = NEUTRAL_US + thrPct * ESC_RANGE_US / 100;
}

void setup() {
  // Safe outputs first, before anything else
  steerServo.attach(STEER_PIN);
  escServo.attach(ESC_PIN);
  steerServo.writeMicroseconds(NEUTRAL_US);
  escServo.writeMicroseconds(NEUTRAL_US);
  Monitor.begin();
  Serial1.begin(CRSF_BAUD);
  Monitor.println("manual_drive started, holding neutral");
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

  updateState(now, linkOk, thrPct, armHigh);
  computeOutputs(linkOk, steerPct, thrPct);
  steerServo.writeMicroseconds(steerUs);
  escServo.writeMicroseconds(escUs);
  steerServo.tick(micros());
  escServo.tick(micros());

  if (now - lastPrintMs >= 250) {
    lastPrintMs = now;
    Monitor.print(state == ST_BOOT ? "BOOT     " : (state == ST_ARMED ? "ARMED    " : "DISARMED "));
    Monitor.print(linkOk ? "link=OK   " : "link=LOST ");
    Monitor.print("steer=");
    Monitor.print(steerPct);
    Monitor.print(" thr=");
    Monitor.print(thrPct);
    Monitor.print(" -> servo_us=");
    Monitor.print(steerUs);
    Monitor.print(" esc_us=");
    Monitor.println(escUs);
  }
}
