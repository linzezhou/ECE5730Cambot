/*
 * CamBot mechanical constants and wiring polarity.
 * Values marked "verify" come from datasheets and must be checked on the robot.
 */
#ifndef CAMBOT_ROBOT_H
#define CAMBOT_ROBOT_H

/* Romi 120:1 gearmotor (119.7576:1) x 12 counts/motor rev (4x quadrature). */
#define ENC_COUNTS_PER_REV      1437.09f
#define WHEEL_RADIUS_M          0.035f      /* 70 mm wheel; verify */
#define WHEEL_TRACK_M           0.141f      /* wheel centre to centre (Romi spec); verify */

/*
 * Ceiling on wheel-speed setpoints from motion commands. The duty limit allows
 * ~15 rad/s; the left wheel needs ~0.53 duty for 10 rad/s (E2/E6), which keeps
 * PI headroom as the battery sags.
 */
#define WHEEL_SPEED_MAX         10.0f       /* rad/s (~0.35 m/s) */

/*
 * Polarity, wiring dependent. Goal: a positive duty rolls that wheel forward
 * AND makes its encoder count increase. Check with the motortest build
 * (`make flash VARIANT=motortest`) and flip the 0/1 here as needed.
 * The two motors are mirrored on the chassis, so expect one side to differ.
 */
#define MOTOR_L_INVERT          0
#define MOTOR_R_INVERT          1   /* verified on the bench 2026-12-04 */
#define ENC_L_INVERT            1   /* verified on the bench 2026-12-04 */
#define ENC_R_INVERT            0

/*
 * Romi motors are rated 4.5 V (3-6 V recommended) while 6x NiMH reach ~8.4 V
 * when full, so duty is capped at 6.0 V / Vbat. Until battery sensing exists,
 * use the full-charge figure: 6.0 / 8.4 = 0.71.
 */
#define MOTOR_DUTY_LIMIT_DEFAULT 0.70f

#endif /* CAMBOT_ROBOT_H */
