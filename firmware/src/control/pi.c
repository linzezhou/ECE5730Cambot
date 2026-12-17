#include "control/pi.h"

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

void pi_init(pi_ctrl_t *c, float kp, float ki, float kff, float out_min, float out_max)
{
    c->kp = kp;
    c->ki = ki;
    c->kff = kff;
    c->out_min = out_min;
    c->out_max = out_max;
    c->integ = 0.0f;
}

void pi_reset(pi_ctrl_t *c)
{
    c->integ = 0.0f;
}

void pi_set_limits(pi_ctrl_t *c, float out_min, float out_max)
{
    c->out_min = out_min;
    c->out_max = out_max;
    c->integ = clampf(c->integ, out_min, out_max);
}

float pi_update(pi_ctrl_t *c, float setpoint, float measured, float dt)
{
    float e = setpoint - measured;
    float base = c->kff * setpoint + c->kp * e;
    float integ = clampf(c->integ + c->ki * e * dt, c->out_min, c->out_max);
    float u = base + integ;

    if (u > c->out_max) {
        u = c->out_max;
        if (e > 0.0f) {
            integ = c->integ;   /* would push further into saturation: hold */
        }
    } else if (u < c->out_min) {
        u = c->out_min;
        if (e < 0.0f) {
            integ = c->integ;
        }
    }

    c->integ = integ;
    return u;
}
