// steering_test: moves ONLY the steering servo in small steps, no radio needed.
// 1500 -> down to 1000 (one way) -> up to 2000 (other way) -> back to 1500, STEP_US every HOLD_MS.
// The Serial Monitor prints each value, so you can see which values move the wheels.
// ESC pin is held at 1500 (neutral) the whole time. Wheels off the ground anyway.
// Wiring: servo white -> D3, servo black -> GND, servo red -> ESC red (ESC on, for 6 V).
#include <Arduino_RouterBridge.h>

#define STEER_PIN D3
#define ESC_PIN D5
#define MIN_US 1000
#define CENTER_US 1500
#define MAX_US 2000
#define STEP_US 50
#define HOLD_MS 1500    // time at each value

int us = CENTER_US;
int dir = -1;           // start going down (toward 1000)
uint32_t stepStartMs = 0;
uint32_t lastPulseMs = 0;

// One 50 Hz frame: both pins high, each drops after its width. Interrupts paused for <= 2 ms.
void pulse(int steerUs, int escUs) {
  int a = steerUs < escUs ? steerUs : escUs;
  int b = steerUs < escUs ? escUs : steerUs;
  int pinA = steerUs < escUs ? STEER_PIN : ESC_PIN;
  int pinB = steerUs < escUs ? ESC_PIN : STEER_PIN;
  uint32_t guard = 0;
  noInterrupts();
  uint32_t t0 = micros();
  digitalWrite(STEER_PIN, HIGH);
  digitalWrite(ESC_PIN, HIGH);
  while ((uint32_t)(micros() - t0) < (uint32_t)a && ++guard < 2000000UL) {}
  digitalWrite(pinA, LOW);
  while ((uint32_t)(micros() - t0) < (uint32_t)b && ++guard < 2000000UL) {}
  digitalWrite(pinB, LOW);
  interrupts();
}

void setup() {
  pinMode(STEER_PIN, OUTPUT);
  pinMode(ESC_PIN, OUTPUT);
  digitalWrite(STEER_PIN, LOW);
  digitalWrite(ESC_PIN, LOW);
  Monitor.begin();
  Monitor.println("steering_test started");
}

void loop() {
  uint32_t now = millis();
  if (now - stepStartMs >= HOLD_MS) {
    stepStartMs = now;
    us += dir * STEP_US;
    if (us <= MIN_US) { us = MIN_US; dir = 1; }
    if (us >= MAX_US) { us = MAX_US; dir = -1; }
    Monitor.print("steering us=");
    Monitor.println(us);
  }
  if (now - lastPulseMs >= 20) {
    lastPulseMs = now;
    pulse(us, CENTER_US);
  }
}
