// Host-test stand-in for Zephyr's PWM API (only what drive_fsd uses). Not used on the board.
#pragma once
#include <cstdint>
typedef uint32_t pwm_flags_t;
typedef int pin_size_t;
struct pwm_dt_spec { const void* dev; uint32_t channel; uint32_t period; pwm_flags_t flags; };
#define PWM_USEC(x) ((uint32_t)(x) * 1000u)
static uint32_t g_pwm_pulse_ns = 0, g_pwm_period_ns = 0;
static int g_pwm_calls = 0;
static inline int pwm_set(const void*, uint32_t, uint32_t period, uint32_t pulse, pwm_flags_t) {
  g_pwm_period_ns = period; g_pwm_pulse_ns = pulse; g_pwm_calls++; return 0;
}
// one PWM channel, mapped to pin 3 (D3)
#define DT_PATH(...) 0
#define PWM_DT_SPEC_GET_BY_IDX(n, i) {nullptr, 0, 0, 0}
#define DT_FOREACH_PROP_ELEM(n, p, fn) fn(n, p, 0)
#define DIGITAL_PIN_GPIOS_FIND_PIN(a, b) 3
#define DT_REG_ADDR(x) 0
#define DT_PHANDLE_BY_IDX(n, p, i) 0
#define DT_PHA_BY_IDX(n, p, i, c) 0
