#include "drivers/motor.h"

#include <math.h>

#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/pwm.h"

#include "board.h"
#include "robot.h"

#define MOTOR_PWM_HZ 20000u

static uint s_slice;
static uint32_t s_top;  /* PWM wrap value; level s_top + 1 = 100 % */
static float s_limit = MOTOR_DUTY_LIMIT_DEFAULT;

static void out_low(uint pin)
{
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);
}

void motor_init(void)
{
    out_low(PIN_STBY);  /* standby first: nothing moves until motor_enable(true) */
    out_low(PIN_AIN1);
    out_low(PIN_AIN2);
    out_low(PIN_BIN1);
    out_low(PIN_BIN2);

    s_slice = pwm_gpio_to_slice_num(PIN_PWMA);
    hard_assert(pwm_gpio_to_slice_num(PIN_PWMB) == s_slice);
    hard_assert(pwm_gpio_to_channel(PIN_PWMA) == PWM_CHAN_A);

    /* 150 MHz / 20 kHz = 7500 counts per period: ~13-bit resolution, no divider. */
    s_top = clock_get_hz(clk_sys) / MOTOR_PWM_HZ - 1u;
    hard_assert(s_top <= 0xFFFFu);

    pwm_config c = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&c, 1);
    pwm_config_set_wrap(&c, (uint16_t)s_top);
    pwm_init(s_slice, &c, false);
    pwm_set_both_levels(s_slice, 0, 0);

    gpio_set_function(PIN_PWMA, GPIO_FUNC_PWM);
    gpio_set_function(PIN_PWMB, GPIO_FUNC_PWM);
    pwm_set_enabled(s_slice, true);
}

void motor_enable(bool on)
{
    gpio_put(PIN_STBY, on);
}

void motor_set_duty_limit(float limit)
{
    s_limit = limit < 0.0f ? 0.0f : (limit > 1.0f ? 1.0f : limit);
}

float motor_get_duty_limit(void)
{
    return s_limit;
}

/* One H-bridge: direction pins from the sign, PWM level from the magnitude. */
static void drive(uint in1, uint in2, uint chan, float duty, bool invert)
{
    if (invert) {
        duty = -duty;
    }
    if (duty > s_limit) {
        duty = s_limit;
    } else if (duty < -s_limit) {
        duty = -s_limit;
    }

    uint32_t level = (uint32_t)(fabsf(duty) * (float)(s_top + 1u) + 0.5f);
    bool fwd = duty > 0.0f;
    bool rev = duty < 0.0f;

    /* Both pins in one write, so the bridge never passes through an unintended state. */
    gpio_put_masked((1u << in1) | (1u << in2),
                    ((uint32_t)fwd << in1) | ((uint32_t)rev << in2));
    pwm_set_chan_level(s_slice, chan, (uint16_t)level);
}

void motor_set(float left, float right)
{
    drive(PIN_AIN1, PIN_AIN2, PWM_CHAN_A, left, MOTOR_L_INVERT);
    drive(PIN_BIN1, PIN_BIN2, PWM_CHAN_B, right, MOTOR_R_INVERT);
}
