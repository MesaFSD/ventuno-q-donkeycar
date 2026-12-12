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

// One 50 Hz frame: both pins high, each drops after its width.
// Timed with delayMicroseconds() (busy wait on the hardware cycle counter).
void pulse(int steerUs, int escUs) {
  int a = steerUs < escUs ? steerUs : escUs;
  int b = steerUs < escUs ? escUs : steerUs;
  int pinA = steerUs < escUs ? STEER_PIN : ESC_PIN;
  int pinB = steerUs < escUs ? ESC_PIN : STEER_PIN;
  digitalWrite(STEER_PIN, HIGH);
  digitalWrite(ESC_PIN, HIGH);
  delayMicroseconds(a);
  digitalWrite(pinA, LOW);
  if (b > a) delayMicroseconds(b - a);
  digitalWrite(pinB, LOW);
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
    // Timing check: how long does a 1000 us wait look to micros()? Should print about 1000.
    uint32_t t = micros();
    delayMicroseconds(1000);
    uint32_t dt = micros() - t;
    Monitor.print("steering us=");
    Monitor.print(us);
    Monitor.print("   timing check (should be ~1000): ");
    Monitor.println(dt);
  }
}
