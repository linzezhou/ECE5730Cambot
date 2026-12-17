// buzzer.c - see buzzer.h
#include <stdbool.h>
#include "pico/stdlib.h"
#include "buzzer.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

// An alert is a list of on/off durations in ms, terminated by 0
static const uint16_t P_STARTUP[]   = { 120, 0 };
static const uint16_t P_BLOCKED[]   = { 150, 0 };
static const uint16_t P_LINK_LOST[] = { 80, 80, 80, 0 };
static const uint16_t P_REAR[]      = { 50, 50, 50, 50, 50, 0 };
static const uint16_t P_ARRIVED[]   = { 70, 70, 70, 70, 400, 0 };

static const uint16_t *cur;          // alert being played, NULL = none
static int      step;                // current segment (even = on, odd = off)
static uint32_t step_end;
static bool     reversing;           // repeating reverse beep
static bool     need_start;
static bool     is_on;

static uint     slice, chan;
static uint16_t half;                // compare level for 50 % duty

static void out(bool on) {
    if (on == is_on) return;         // only touch the hardware on a change
    is_on = on;
    pwm_set_chan_level(slice, chan, on ? half : 0);   // on = 50 % square wave, off = held low
}

void buzzer_init(void) {
    gpio_set_function(BUZZER_PIN, GPIO_FUNC_PWM);
    slice = pwm_gpio_to_slice_num(BUZZER_PIN);
    chan  = pwm_gpio_to_channel(BUZZER_PIN);
    // counts per period = sys clock / frequency (150 MHz / 4 kHz = 37500); divide if > 16 bits
    uint32_t period = clock_get_hz(clk_sys) / BUZZER_FREQ_HZ;
    float div = 1.0f;
    while (period > 65535u) { period /= 2; div *= 2.0f; }
    pwm_set_clkdiv(slice, div);
    pwm_set_wrap(slice, (uint16_t)(period - 1));
    half = (uint16_t)(period / 2);
    pwm_set_chan_level(slice, chan, 0);
    pwm_set_enabled(slice, true);

    is_on = false;
}

void buzzer_play(beep_t b) {
    switch (b) {
    case BEEP_STARTUP:   cur = P_STARTUP;   break;
    case BEEP_BLOCKED:   cur = P_BLOCKED;   break;
    case BEEP_LINK_LOST: cur = P_LINK_LOST; break;
    case BEEP_REAR:      cur = P_REAR;      break;
    case BEEP_ARRIVED:   cur = P_ARRIVED;   break;
    default:             cur = NULL;        break;
    }
    step = 0;
    need_start = (cur != NULL);
}

void buzzer_set_reversing(bool on) {
    reversing = on;
}

void buzzer_update(uint32_t now_ms) {
    if (cur) {                                   // alerts take priority
        if (need_start) { step_end = now_ms + cur[0]; need_start = false; }
        if ((int32_t)(now_ms - step_end) >= 0) {
            step++;
            if (cur[step] == 0) { cur = NULL; out(false); return; }
            step_end = now_ms + cur[step];
        }
        out((step % 2) == 0);
        return;
    }
    if (reversing) {                             // reverse beep: 120 ms on, 280 ms off
        out((now_ms % 400) < 120);
        return;
    }
    out(false);
}
