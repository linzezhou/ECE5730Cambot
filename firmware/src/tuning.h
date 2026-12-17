/*
 * Controller gains. Each wheel is identified and tuned separately.
 *
 * PLACEHOLDERS from datasheet estimates — replace after system identification.
 *
 * Bench check 2026-12-04 (wheels off the ground, 1 Hz heartbeat, steady state only):
 *     open loop, duty 0.30         ->  L 5.09 rad/s,  R 5.89 rad/s
 *     closed loop, 8 rad/s setpoint ->  L duty 0.435, R duty 0.396
 * Two points per wheel fit speed = K * (duty - d0) with K ~ 21.6 (L) / 22.0 (R)
 * and dead zone d0 ~ 0.064 (L) / 0.032 (R): the slope matches WHEEL_MODEL_K, the
 * left/right difference is mostly static friction, which the integrator absorbs.
 * Step logs (doc/experiments.md E5/E6): open-loop tau 45-55 ms on both wheels,
 * matching WHEEL_MODEL_TAU; closed loop 0 -> 8 rad/s overshoot ~3 %, 5 % settling
 * 114-156 ms. Gains kept.
 *
 * Plant model per wheel (open-loop step, duty -> wheel speed):
 *     G(s) = K / (tau*s + 1)      K in (rad/s) per unit duty, tau in s
 * Estimate used here: 120:1 Romi motor ~150 rpm (15.7 rad/s) at 6 V, reached at
 * duty 0.71 on an 8.4 V pack  ->  K ~ 22 (rad/s)/duty;  tau ~ 50 ms (guess).
 *
 * PI by pole cancellation, closed loop ~ first order with time constant Tc:
 *     kp = tau / (K * Tc),   ki = 1 / (K * Tc)
 * With Tc = 40 ms: kp = 0.057, ki = 1.14. Tc stays >= 4x the 10 ms speed
 * low-pass in wheel_loop.c, whose lag this formula ignores.
 *
 * Feedforward (kff = 1/K) is off. In simulation (tests/test_pi.c, `make test`)
 * a K that is 30 % higher than assumed gives 25-38 % overshoot with
 * feedforward on, at any PI tuning; and K in duty units moves with battery voltage
 * (8.4 V -> 7.2 V is already -15 %). Re-enable only after identification,
 * scaled by measured Vbat.
 *
 * Simulated with these gains: nominal 8 rad/s step settles (2 %) in ~100 ms with
 * no overshoot; with K +/-30 % and tau x2 / x0.5, overshoot stays < 13 % and
 * settling is 170-380 ms.
 */
#ifndef CAMBOT_TUNING_H
#define CAMBOT_TUNING_H

/* Left wheel: duty per rad/s error, duty per (rad/s * s), duty per rad/s setpoint */
#define WHEEL_L_KP      0.057f
#define WHEEL_L_KI      1.14f
#define WHEEL_L_KFF     0.0f

/* Right wheel */
#define WHEEL_R_KP      0.057f
#define WHEEL_R_KI      1.14f
#define WHEEL_R_KFF     0.0f

/* Model the placeholder gains were designed for (used by the host simulation). */
#define WHEEL_MODEL_K   22.0f   /* (rad/s) per unit duty */
#define WHEEL_MODEL_TAU 0.050f  /* s */

#endif /* CAMBOT_TUNING_H */
