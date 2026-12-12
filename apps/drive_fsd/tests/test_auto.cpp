// Host test for apps/drive_fsd/sketch/sketch.ino (mode 0, radio frames injected).
#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>

static uint32_t g_millis = 0;
uint32_t millis() { return g_millis; }
static uint32_t g_microExtra = 0;   // advances each call so busy-waits finish
uint32_t micros() { g_microExtra += 25000; return g_millis * 1000UL + g_microExtra; }  // big steps: calibration finishes fast
static int g_irqDepth = 0;
void noInterrupts() { g_irqDepth++; }
void interrupts() { g_irqDepth--; }
#define D3 3
#define D5 5
#define HIGH 1
#define LOW 0
#define OUTPUT 1
void pinMode(int, int) {}
static int g_pinLevel[16] = {0};
static int g_pulses[16] = {0};
void digitalWrite(int p, int v) { if (v && !g_pinLevel[p]) g_pulses[p]++; g_pinLevel[p] = v; }

struct FakeSerial {
  std::deque<uint8_t> q;
  void begin(long) {}
  int available() { return (int)q.size(); }
  int read() { uint8_t b = q.front(); q.pop_front(); return b; }
  void write(const uint8_t* d, size_t n) { for (size_t i = 0; i < n; i++) q.push_back(d[i]); }
} Serial1;

struct FakeMonitor {
  void begin() {}
  template <class T> void print(T) {}
  template <class T> void println(T) {}
} Monitor;

typedef void (*AutoFn)(int32_t, int32_t);
struct FakeBridge {
  AutoFn fn = nullptr;
  void (*killFn)() = nullptr;
  int notifies = 0;
  void begin() {}
  void provide(const char*, AutoFn f) { fn = f; }
  void provide(const char*, void (*f)()) { killFn = f; }
  template <class... A> void notify(const char*, A...) { notifies++; }
} Bridge;

#include "../sketch/sketch.ino"

static int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); fails++; } else printf("ok:   %s\n", msg); } while (0)

static void sendRC(int s, int t, int a, int m) {
  uint16_t c[16];
  for (int i = 0; i < 16; i++) c[i] = 992;
  c[STEER_CH] = s; c[THR_CH] = t; c[ARM_CH] = a; c[MODE_CH] = m;
  uint8_t f[26];
  f[0] = 0xC8; f[1] = 24; f[2] = 0x16;
  uint32_t bits = 0; uint8_t nb = 0, o = 3;
  for (int i = 0; i < 16; i++) {
    bits |= (uint32_t)c[i] << nb; nb += 11;
    while (nb >= 8) { f[o++] = bits & 0xFF; bits >>= 8; nb -= 8; }
  }
  f[25] = crc8(f + 2, 23);
  Serial1.write(f, 26);
}

// run ms; radio every 20 ms (if radio); Linux command every 50 ms (if cmd)
static bool g_radio = true, g_cmd = false;
static int g_cs = 0, g_ct = 0;
static void run(int ms, int s, int t, int a, int m) {
  uint32_t end = g_millis + ms;
  for (; g_millis < end; g_millis++) {
    if (g_radio && g_millis % 20 == 0) sendRC(s, t, a, m);
    if (g_cmd && g_millis % 50 == 0) Bridge.fn(g_cs, g_ct);
    loop();
  }
}

const int LO = 172, HI = 1811, CEN = 992;
static int pctUs(int p, int range) { return 1500 + p * range / 100; }

int main() {
  setup();
  CHECK(Bridge.fn != nullptr, "auto_cmd registered with Bridge");
  CHECK(escServo.us == 1500 && steerServo.us == 1500, "setup writes neutral");

  // Linux sending full commands during boot: nothing moves
  g_cmd = true; g_cs = 100; g_ct = 100;
  run(2900, CEN, CEN, HI, HI);
  CHECK(escServo.us == 1500, "boot hold ignores Linux commands");

  // Cannot arm while in AUTO mode
  run(200, CEN, CEN, LO, HI);
  run(300, CEN, CEN, HI, HI);
  CHECK(state == ST_DISARMED && escServo.us == 1500, "cannot arm while mode switch is AUTO");

  // Arm in MANUAL
  run(100, CEN, CEN, LO, LO);
  run(100, CEN, CEN, HI, LO);
  CHECK(state == ST_ARMED, "arms in MANUAL");
  run(100, CEN, CEN, HI, LO);
  CHECK(escServo.us == 1500 && source == SRC_MANUAL, "MANUAL ignores Linux commands (sticks centered)");

  // Switch to AUTO: Linux drives, auto caps apply
  run(100, CEN, CEN, HI, HI);
  CHECK(source == SRC_AUTO, "AUTO: computer drives");
  CHECK(escUs == pctUs(AUTO_FWD_CAP_PCT, 500), "AUTO forward capped at 15% (1575 us)");
  CHECK(steerUs == 1900, "AUTO steering full right = 1900 us");
  g_ct = -100;
  run(100, CEN, CEN, HI, HI);
  CHECK(escUs == 1500, "AUTO reverse cap 0: computer cannot reverse");
  g_cs = -40; g_ct = 10;
  run(100, CEN, CEN, HI, HI);
  CHECK(steerUs == pctUs(-40, 400) && escUs == pctUs(10, 500), "AUTO partial command passes through");
  g_cs = 500; g_ct = 999;
  run(100, CEN, CEN, HI, HI);
  CHECK(steerUs == 1900 && escUs == pctUs(AUTO_FWD_CAP_PCT, 500), "out-of-range commands clamped");

  // Stick override
  g_cs = 100; g_ct = 100;
  run(100, CEN, 172, HI, HI);
  CHECK(source == SRC_MANUAL && escUs == pctUs(-REV_CAP_PCT, 500), "AUTO: pulling stick back overrides computer");
  run(100, 1100, CEN, HI, HI);
  CHECK(source == SRC_AUTO, "small stick wiggle (under override) does not override");

  // Linux stops sending -> neutral within timeout
  run(100, CEN, CEN, HI, HI);
  g_cmd = false;
  uint32_t t0 = g_millis, neutralAt = 0;
  for (int i = 0; i < 400; i++) {
    run(1, CEN, CEN, HI, HI);
    if (!neutralAt && escUs == 1500 && steerUs == 1500) neutralAt = g_millis - t0;
  }
  printf("Linux silence to neutral: %u ms\n", neutralAt);
  CHECK(neutralAt > 0 && neutralAt <= AUTO_CMD_TIMEOUT_MS + 50, "Linux command timeout -> neutral within 250 ms");
  CHECK(source == SRC_AUTO_STALE && state == ST_ARMED, "stays armed, shows AUTO-NO-CMD");

  // Linux comes back -> resumes
  g_cmd = true; g_cs = 0; g_ct = 10;
  run(100, CEN, CEN, HI, HI);
  CHECK(source == SRC_AUTO && escUs == pctUs(10, 500), "Linux commands return -> AUTO resumes");

  // Radio lost in AUTO -> neutral + disarmed even though Linux still sends
  g_radio = false;
  run(400, CEN, CEN, HI, HI);
  CHECK(state == ST_DISARMED && escUs == 1500, "radio lost in AUTO: neutral and disarmed");
  g_radio = true;
  run(300, CEN, CEN, HI, HI);
  CHECK(state == ST_DISARMED, "radio back: stays disarmed until re-armed in MANUAL");

  // Arm switch low in AUTO
  run(100, CEN, CEN, LO, LO); run(100, CEN, CEN, HI, LO); run(100, CEN, CEN, HI, HI);
  CHECK(source == SRC_AUTO, "re-armed, back in AUTO");
  run(30, CEN, CEN, LO, HI);
  CHECK(state == ST_DISARMED && escUs == 1500, "arm switch low in AUTO: neutral within 30 ms");

  // Manual caps unchanged
  run(100, CEN, CEN, HI, LO);
  run(100, CEN, HI, HI, LO);
  CHECK(escUs == pctUs(FWD_CAP_PCT, 500), "MANUAL forward cap still 30%");

  // Timestamp written between reads (age negative) must not count as stale or wrap
  autoCmdMs = g_millis + 5; autoCmdCount++;
  computeOutputs(g_millis, true, 0, 0, true);
  CHECK(source == SRC_AUTO, "command timestamp slightly ahead of loop time handled");

  CHECK(Bridge.notifies > 50, "status sent to Linux");

  // ---- KILL ----
  autoCmdMs = 0;   // undo the timestamp poke above
  run(100, CEN, CEN, LO, LO); run(100, CEN, CEN, HI, LO);
  g_cmd = true; g_cs = 50; g_ct = 50;
  run(100, CEN, CEN, HI, HI);
  CHECK(state == ST_ARMED && escUs > 1500, "armed and driving in AUTO before kill");
  CHECK(Bridge.killFn != nullptr, "kill registered with Bridge");
  Bridge.killFn();
  run(1, CEN, CEN, HI, HI);
  CHECK(killLatched && escUs == 1500 && steerUs == 1500 && state == ST_DISARMED, "KILL: neutral and disarmed on the next loop");
  run(2000, CEN, CEN, HI, HI);
  CHECK(killLatched && escUs == 1500, "kill stays latched (kill msgs stopped, switch still high)");
  run(100, CEN, HI, HI, LO);
  CHECK(escUs == 1500, "manual stick cannot drive while killed");
  // kill messages keep coming (dashboard still latched): switch low does not clear
  for (int i = 0; i < 10; i++) { Bridge.killFn(); run(50, CEN, CEN, LO, LO); }
  CHECK(killLatched, "switch low does not clear while kill is still being sent");
  run(600, CEN, CEN, LO, LO);
  CHECK(!killLatched && state == ST_DISARMED, "kill released + switch low: kill clears, still disarmed");
  run(100, CEN, CEN, HI, LO);
  CHECK(state == ST_ARMED, "normal re-arm works after kill clears");
  Bridge.killFn(); run(1, CEN, CEN, HI, LO);
  CHECK(killLatched && escUs == 1500, "kill works in MANUAL too");

  // Pulse output
  escServo.writeMicroseconds(3000);
  CHECK(escServo.us == 2000, "pulse width clamped to 2000 max");
  escServo.writeMicroseconds(200);
  CHECK(escServo.us == 1000, "pulse width clamped to 1000 min");
  int p3 = g_pulses[D3], p5 = g_pulses[D5];
  run(1000, CEN, CEN, LO, LO);
  int n3 = g_pulses[D3] - p3, n5 = g_pulses[D5] - p5;
  CHECK(n3 >= 45 && n3 <= 51 && n5 >= 45 && n5 <= 51, "about 50 pulses per second on both pins");
  CHECK(g_pinLevel[D3] == 0 && g_pinLevel[D5] == 0, "both pins low between pulses");
  CHECK(g_irqDepth == 0, "interrupts always turned back on");
  printf(fails ? "\n%d FAILED\n" : "\nALL PASSED\n", fails);
  return fails;
}
