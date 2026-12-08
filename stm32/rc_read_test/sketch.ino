// Sketch 1: read CRSF from the RP3 and print channels.
// TEST_LOOPBACK 2: no wire needed. Fake frames are fed straight into the parser.
// TEST_LOOPBACK 1: sketch sends fake frames out D1 and reads them on D0.
//   Put one jumper wire from D1 to D0. No RP3 needed.
// TEST_LOOPBACK 0: real use. RP3 TX wire goes to D0. Remove the jumper.
#include <Arduino_RouterBridge.h>

#ifndef TEST_LOOPBACK
#define TEST_LOOPBACK 2
#endif
#define CRSF_BAUD 420000      // ELRS default. Match the baud your RP3 uses.
#define STEER_CH 0            // right stick left/right (channel 1)
#define THR_CH 1              // right stick up/down (channel 2)
#define DEADZONE_PCT 5
#define LINK_TIMEOUT_MS 200

#define CRSF_SYNC 0xC8
#define CRSF_TYPE_RC 0x16

uint16_t ch[16];
uint32_t frames = 0;
uint32_t badCrc = 0;
uint32_t lastFrameMs = 0;
uint32_t lastTxMs = 0;
uint32_t lastPrintMs = 0;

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

// body = type + 22 payload bytes + crc. Returns true if a good RC frame was decoded.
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

// stick value (172..1811, center 992) to -100..+100 with a dead zone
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

void setup() {
  Monitor.begin();
  Serial1.begin(CRSF_BAUD);
  Monitor.println("rc_read_test started");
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
  if (now - lastPrintMs >= 250) {
    lastPrintMs = now;
    if (linkOk) {
      Monitor.print("LINK OK steer=");
      Monitor.print(stickPct(ch[STEER_CH]));
      Monitor.print(" thr=");
      Monitor.print(stickPct(ch[THR_CH]));
      Monitor.print(" | ch:");
      for (uint8_t i = 0; i < 16; i++) { Monitor.print(" "); Monitor.print((int)ch[i]); }
      Monitor.print(" | badCrc=");
      Monitor.println((int)badCrc);
    } else {
      Monitor.println("LINK LOST");
    }
  }
}
