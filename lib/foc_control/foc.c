/**
 * Gimbal motor control without encoders, see foc.h. Run by the gimbal drive task (gimbal.c) at 1 kHz.
 */
#include <math.h>

#include "pico/stdlib.h"
#include "foc.h"

// camera / base IMU angles (deg, gimbal frame), written by the drive task (gimbal.c)
volatile float imu_pitch = 0, imu_roll = 0, base_pitch = 0, base_roll = 0;

// PID 2026-12-06: pitch 0 4.5 0, roll 0 2 0.02. Pitch has a ~19 Hz rotor resonance on the magnetic spring that the
// 100 Hz IMU loop cannot damp: kp 0.3 or kd 0.01 made it oscillate by itself after a kick (logs/20261206_164511_kp_sweep,
// _164636_ki_sweep), kp 0.2 still stable, kp gave no faster recovery. Roll: kp made it oscillate, kd 0.01-0.03 damps it
// (logs/20261206_164826_roll_kd)
// kff 1: base IMU sign / scale checked 2026-12-06 (base_imu.h); without a base IMU base = 0, no effect
// pitch carries the camera weight: a bit more hold voltage than roll
axis_t axis_pitch = { .kp = 0.0f, .ki = 4.5f, .kff = 1.0f, .uhold = PITCH_UHOLD_V, .dir = 1,
                      .min_deg = PITCH_MIN_DEG, .max_deg = PITCH_MAX_DEG,
                      .imu = &imu_pitch, .base = &base_pitch, .phase = setPhaseVoltage, .pwm = setPwm };
axis_t axis_roll  = { .kp = 0.0f, .ki = 2.0f, .kd = 0.02f, .kff = 1.0f, .uhold = ROLL_UHOLD_V, .dir = 1,
                      .min_deg = ROLL_MIN_DEG, .max_deg = ROLL_MAX_DEG,
                      .imu = &imu_roll, .base = &base_roll, .phase = setPhaseVoltage_roll, .pwm = setPwm_roll };

// ==================================================================
// Helpers
// ==================================================================
float Mech2ElecAngle (float mech_angle){
    return mech_angle * POLE_PAIRS;
}

// Normalize an angle to [0, 2pi)
float Normalize_Angle (float angle){
    while (angle < 0.0f) angle += 2 * PI;
    while (angle >= 2 * PI) angle -= 2 * PI;
    return angle;
}

// Wrap an angle to [-pi, pi) (shortest way)
float Wrap_PI (float angle){
    return Normalize_Angle(angle + PI) - PI;
}

// angle difference wrapped to [-180, 180) deg: the IMU angle jumps 180 -> -180, the difference must not
float Wrap_180 (float deg){
    return Wrap_PI(deg * DEG2RAD) * RAD2DEG;
}

float Axis_Cam (const axis_t *a)  { return Wrap_180(*a->imu); }
float Axis_Base (const axis_t *a) { return Wrap_180(*a->base); }

// Inverse Park + Clarke (Ud not used). The field direction is set by angle_el; the boot calibration
// measures where electrical 0 is, so no fixed electrical offset is needed here.
static void phase_voltage (void (*pwm)(float, float, float), float Uq, float angle_el){
    angle_el = Normalize_Angle(angle_el);
    float Ualpha = -Uq * sinf(angle_el);
    float Ubeta  =  Uq * cosf(angle_el);
    pwm(Ualpha + HALF_V, (SQRT3 * Ubeta - Ualpha) / 2 + HALF_V, (-Ualpha - SQRT3 * Ubeta) / 2 + HALF_V);
}
void setPhaseVoltage (float Uq, float Ud, float angle_el)      { (void)Ud; phase_voltage(setPwm, Uq, angle_el); }
void setPhaseVoltage_roll (float Uq, float Ud, float angle_el) { (void)Ud; phase_voltage(setPwm_roll, Uq, angle_el); }

// ==================================================================
// Mode 6: constant-current stepping
// ==================================================================
// Entering mode 6: hold the field where the rotor is now (motor angle from the IMUs), integral bumpless
static void Field_Enter (axis_t *a){
    float m = Axis_Cam(a) - Axis_Base(a);
    float e = a->target - Axis_Cam(a);
    a->now = a->cmd = m;
    a->integ = constrain(m - (a->target - a->kff * Axis_Base(a)) - a->kp * e, -FIELD_I_LIMIT, FIELD_I_LIMIT);
    a->last_cam = Axis_Cam(a);
    a->last_us = time_us_64();
}

// Each camera IMU sample: feedforward + PID on the camera angle -> motor angle command
static void Field_Loop (axis_t *a){
    // slipped (rotor no longer under the held field): re-lock the field on the rotor, integral bumpless again.
    // Needs the base IMU: without it motor = cam, so tilting the base looked like a slip (109 false re-locks)
    if (a->slip_check && fabsf(Wrap_180(a->now - (Axis_Cam(a) - Axis_Base(a)))) > FIELD_SLIP_DEG) {
        a->slips++;
        Field_Enter(a);
        return;
    }
    uint64_t now_us = time_us_64();
    float dt = fmaxf((now_us - a->last_us) * 1e-6f, 1e-3f);
    float cam = Axis_Cam(a);
    float e = a->target - cam;
    float rate = (cam - a->last_cam) / dt;
    a->last_us = now_us;
    a->last_cam = cam;
    a->integ = constrain(a->integ + a->ki * e * dt, -FIELD_I_LIMIT, FIELD_I_LIMIT);
    float cmd = a->target - a->kff * Axis_Base(a) + a->kp * e + a->integ - a->kd * rate;
    a->cmd = constrain(cmd, a->min_deg, a->max_deg);
}

// Each drive tick: the held field follows cmd at most FIELD_RATE_DPS (smooth between 10 ms IMU samples)
static void Field_Drive (axis_t *a){
    uint64_t now_us = time_us_64();
    float step = FIELD_RATE_DPS * fminf((now_us - a->drive_us) * 1e-6f, 0.01f);
    a->drive_us = now_us;
    a->now += constrain(a->cmd - a->now, -step, step);
    a->phase(a->uhold, 0, a->dir * Mech2ElecAngle(a->now * DEG2RAD) + a->e0);
}

// ==================================================================
// One drive tick (1 kHz) of one axis
// ==================================================================
void Axis_Run (axis_t *a, bool imu_new){
    uint64_t now_us = time_us_64();
    if (a->mode != a->last_mode) {              // entering a mode
        if (a->mode == 0) a->phase(0, 0, 0);    // Uq 0 = all phases at HALF_V = released
        if (a->mode == 1) a->drive_us = now_us;
        if (a->mode == 6) { a->drive_us = now_us; Field_Enter(a); }
        a->last_mode = a->mode;
    }
    if (a->mode == 6) {
        if (imu_new) Field_Loop(a);
        Field_Drive(a);
    }
    else if (a->mode == 1) {                    // open loop: field turns at ol_speed, fixed voltage
        float dt = fminf((now_us - a->drive_us) * 1e-6f, 0.01f);
        a->drive_us = now_us;
        a->ol_angle = Normalize_Angle(a->ol_angle + a->ol_speed * dt);
        a->phase(OPEN_LOOP_UQ, 0, Mech2ElecAngle(a->ol_angle));
    }
    // mode 2: the phase voltages were set by the command, mode 0: released on entry
}
