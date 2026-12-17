#include "foc_pwm.h"

#include "hardware/pwm.h"

// Variables to hold PWM slice / channel numbers
uint slice_pitch_u_num, slice_pitch_v_num, slice_pitch_w_num ;
uint chan_pitch_u, chan_pitch_v, chan_pitch_w ;
uint slice_roll_u_num, slice_roll_v_num, slice_roll_w_num ;
uint chan_roll_u, chan_roll_v, chan_roll_w ;

// Clamp val to [min, max]
float constrain(float val, float min, float max) {
    if (val > max) return max ;
    if (val < min) return min ;
    return val ;
}

// Configure one PWM pin: GPIO function, wrap, clkdiv
static void pwm_setup_pin(uint gpio, uint *slice, uint *chan) {
    gpio_set_function(gpio, GPIO_FUNC_PWM);
    *slice = pwm_gpio_to_slice_num(gpio);
    *chan  = pwm_gpio_to_channel(gpio);
    // This section configures the period of the PWM signals 20k Hz
    pwm_set_wrap(*slice, WRAPVAL) ;
    pwm_set_clkdiv(*slice, CLKDIV) ;
    pwm_set_counter(*slice, 0) ;
}

void pwm_reset_all () {
    pwm_setup_pin(PWM_PITCH_U, &slice_pitch_u_num, &chan_pitch_u);
    pwm_setup_pin(PWM_PITCH_V, &slice_pitch_v_num, &chan_pitch_v);
    pwm_setup_pin(PWM_PITCH_W, &slice_pitch_w_num, &chan_pitch_w);
    pwm_setup_pin(PWM_ROLL_U, &slice_roll_u_num, &chan_roll_u);
    pwm_setup_pin(PWM_ROLL_V, &slice_roll_v_num, &chan_roll_v);
    pwm_setup_pin(PWM_ROLL_W, &slice_roll_w_num, &chan_roll_w);
}

// Set the three phase voltages (0 - VOLTAGE_LIMIT volts).
// Each voltage is converted to a duty cycle (U / VOLTAGE_POWER_SUPPLY),
// clamped to [0, 1], and scaled to the PWM counter range.
// The PWM compare registers are double-buffered in hardware, so new
// levels take effect at the next period boundary without glitches.
void setPwm(float Uu, float Uv, float Uw) {
    float dc_u = constrain(constrain(Uu, 0, VOLTAGE_LIMIT) / VOLTAGE_POWER_SUPPLY, 0.0f, 1.0f) ;
    float dc_v = constrain(constrain(Uv, 0, VOLTAGE_LIMIT) / VOLTAGE_POWER_SUPPLY, 0.0f, 1.0f) ;
    float dc_w = constrain(constrain(Uw, 0, VOLTAGE_LIMIT) / VOLTAGE_POWER_SUPPLY, 0.0f, 1.0f) ;
    pwm_set_chan_level(slice_pitch_u_num, chan_pitch_u, (uint16_t)(dc_u * WRAPVAL)) ;
    pwm_set_chan_level(slice_pitch_v_num, chan_pitch_v, (uint16_t)(dc_v * WRAPVAL)) ;
    pwm_set_chan_level(slice_pitch_w_num, chan_pitch_w, (uint16_t)(dc_w * WRAPVAL)) ;
}

// Same as setPwm, for the roll motor
void setPwm_roll(float Uu, float Uv, float Uw) {
    float dc_u = constrain(constrain(Uu, 0, VOLTAGE_LIMIT) / VOLTAGE_POWER_SUPPLY, 0.0f, 1.0f) ;
    float dc_v = constrain(constrain(Uv, 0, VOLTAGE_LIMIT) / VOLTAGE_POWER_SUPPLY, 0.0f, 1.0f) ;
    float dc_w = constrain(constrain(Uw, 0, VOLTAGE_LIMIT) / VOLTAGE_POWER_SUPPLY, 0.0f, 1.0f) ;
    pwm_set_chan_level(slice_roll_u_num, chan_roll_u, (uint16_t)(dc_u * WRAPVAL)) ;
    pwm_set_chan_level(slice_roll_v_num, chan_roll_v, (uint16_t)(dc_v * WRAPVAL)) ;
    pwm_set_chan_level(slice_roll_w_num, chan_roll_w, (uint16_t)(dc_w * WRAPVAL)) ;
}
