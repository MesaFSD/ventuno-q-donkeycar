// servo_set: type a pulse width (1000-2000) in the Serial Monitor, press Enter, the steering servo goes there.
// Type c for center (1500). ESC pin is held at 1500 (neutral) the whole time. Wheels off the ground.
// Wiring: servo white -> D3, servo black -> GND, servo red -> ESC red (ESC on, for 6 V).
// If your Serial Monitor has no input box: change START_US below and press Run again.
#include <Arduino_RouterBridge.h>

#define STEER_PIN D3
#define ESC_PIN D5
#define START_US 1500
#define MIN_US 1000
#define MAX_US 2000

int us = START_US;
char buf[8];
uint8_t len = 0;
uint32_t lastPulseMs = 0;
uint32_t lastReadMs = 0;
uint32_t lastPrintMs = 0;

// ---- Pulse timing that does not depend on the clock during the pulse ----
// At startup we measure how many empty loop turns take 1 us (interrupts on, best of 5 runs).
// Each pulse then pauses interrupts (max 2 ms) and counts loop turns, so no other thread
// can stretch it and no timer has to keep running while interrupts are off.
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

// One 50 Hz frame: both pins high, each drops after its width. Interrupts paused for <= 2 ms.
void pulse(int steerUs, int escUs) {
  int a = steerUs < escUs ? steerUs : escUs;
  int b = steerUs < escUs ? escUs : steerUs;
  int pinA = steerUs < escUs ? STEER_PIN : ESC_PIN;
  int pinB = steerUs < escUs ? ESC_PIN : STEER_PIN;
  uint32_t nA = (uint32_t)(a * spinPerUs);
  uint32_t nB = (uint32_t)((b - a) * spinPerUs);
  noInterrupts();
  digitalWrite(STEER_PIN, HIGH);
  digitalWrite(ESC_PIN, HIGH);
  spin(nA);
  digitalWrite(pinA, LOW);
  spin(nB);
  digitalWrite(pinB, LOW);
  interrupts();
}

void apply(const char* s) {
  if (s[0] == 'c' || s[0] == 'C') { us = 1500; }
  else {
    int v = atoi(s);
    if (v == 0) { Monitor.println("type a number 1000-2000, or c"); return; }
    if (v < MIN_US) v = MIN_US;
    if (v > MAX_US) v = MAX_US;
    us = v;
  }
  Monitor.print("steering set to ");
  Monitor.println(us);
}

void setup() {
  pinMode(STEER_PIN, OUTPUT);
  pinMode(ESC_PIN, OUTPUT);
  digitalWrite(STEER_PIN, LOW);
  digitalWrite(ESC_PIN, LOW);
  Monitor.begin();
  calibrateSpin();
  Monitor.print("loop turns per us: ");
  Monitor.println(spinPerUs);
  Monitor.println("servo_set ready. Type 1000-2000 and Enter. c = center.");
}

void loop() {
  uint32_t now = millis();
  if (now - lastPulseMs >= 20) {
    lastPulseMs = now;
    pulse(us, 1500);
  }
  if (now - lastReadMs >= 50) {          // check for typed input 20x per second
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
    Monitor.print("steering us=");
    Monitor.print(us);
    Monitor.print("   loop turns per us: ");
    Monitor.println(spinPerUs);
  }
}
