// steering_test: moves ONLY the steering servo, full left / center / full right, no radio needed.
// ESC pin is held at 1500 (neutral) the whole time. Wheels off the ground anyway.
// Wiring: servo white -> D3, servo black -> GND, servo red -> ESC red (ESC on, for 6 V).
#include <Arduino_RouterBridge.h>

#define STEER_PIN D3
#define ESC_PIN D5
#define LEFT_US 1100    // full left. Go toward 1000 only if the wheels are not at the end yet.
#define CENTER_US 1500
#define RIGHT_US 1900   // full right. Go toward 2000 only if the wheels are not at the end yet.
#define HOLD_MS 2000    // time at each position

const int steps[4] = {CENTER_US, LEFT_US, CENTER_US, RIGHT_US};
const char* names[4] = {"CENTER", "LEFT", "CENTER", "RIGHT"};
int stepIdx = 0;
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
    stepIdx = (stepIdx + 1) % 4;
    Monitor.print("steering ");
    Monitor.print(names[stepIdx]);
    Monitor.print("  us=");
    Monitor.println(steps[stepIdx]);
  }
  if (now - lastPulseMs >= 20) {
    lastPulseMs = now;
    pulse(steps[stepIdx], CENTER_US);
  }
}
