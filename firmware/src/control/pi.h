/*
 * Discrete PI controller with feedforward and anti-windup.
 *
 *   u = kff * setpoint + kp * e + I,   I += ki * e * dt,   u clamped to [out_min, out_max]
 *
 * Anti-windup is conditional integration: while the output is saturated, the
 * integrator does not move further in the saturating direction. In addition the
 * integrator itself is clamped to [out_min, out_max], so it can never hold more
 * than one full output range.
 *
 * Pure C, no hardware or RTOS dependencies, so it is unit-tested on the host
 * (tests/test_pi.c, `make test`).
 */
#ifndef CAMBOT_PI_H
#define CAMBOT_PI_H

typedef struct {
    float kp;       /* output per unit error */
    float ki;       /* output per (unit error * second) */
    float kff;      /* output per unit setpoint (1 / plant DC gain) */
    float out_min;
    float out_max;
    float integ;    /* integrator state, in output units */
} pi_ctrl_t;

void pi_init(pi_ctrl_t *c, float kp, float ki, float kff, float out_min, float out_max);

/* Clears the integrator, e.g. on a mode switch. */
void pi_reset(pi_ctrl_t *c);

/* Changes the output range (e.g. battery-dependent duty limit); re-clamps the integrator. */
void pi_set_limits(pi_ctrl_t *c, float out_min, float out_max);

/* One step; returns the clamped output. */
float pi_update(pi_ctrl_t *c, float setpoint, float measured, float dt);

#endif /* CAMBOT_PI_H */
