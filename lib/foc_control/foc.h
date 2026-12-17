#ifndef FOC_H
#define FOC_H
/**
 * Gimbal motor control without encoders: one axis_t per motor (pitch, roll), run by the gimbal
 * drive task (gimbal.c) at 1 kHz. Only that task changes an axis_t (commands are queued to it).
 *
 * Modes (axis_t.mode)
 *   0 released (all phases at HALF_V)
 *   1 open-loop speed: the field turns at ol_speed (no feedback, for checking the motor / wiring)
 *   2 manual phase voltages (p / P command)
 *   6 constant-current stepping: a fixed voltage (uhold) holds the field at an electrical angle,
 *     the rotor follows it like a stepper.
 *     cam = camera IMU angle, base = base IMU angle of this axis, both absolute (gravity, calibration
 *     and mounting offsets below / in base_imu.h, base = 0 without a base IMU), so the motor angle
 *     (relative to the base) is m = cam - base and target 0 = camera level, whatever the pose at boot.
 *       each IMU sample (100 Hz): cmd = (target - kff * base) + kp * e + ki * integral(e) - kd * d(cam)/dt
 *                                 e = target - cam
 *       each drive tick (1 kHz):  held field moves toward cmd (at most FIELD_RATE_DPS),
 *                                 electrical angle = dir * POLE_PAIRS * field + e0
 *     dir / e0 come from the boot calibration (gimbal.c, field_boot), no encoder needed.
 */
#include <stdbool.h>
#include <stdint.h>
#include "foc_pwm.h"

// FIT1034 Parameters
#define POLE_PAIRS 7

#define PI 3.1415926f
#define SQRT3 1.7320508f
#define DEG2RAD (PI / 180.0f)
#define RAD2DEG (180.0f / PI)
// Phases swing around HALF_V inside 0 - VOLTAGE_LIMIT (setPwm clamps there), so the sine is
// never clipped while |Uq| <= VOLTAGE_LIMIT/2. All phases at HALF_V = motor released.
#define HALF_V    (VOLTAGE_LIMIT / 2.0f)
#define UQ_LIMIT  HALF_V            // max hold / open-loop voltage without clipping (V)
// [gimbal] Default hold voltages, absolute (V). With VOLTAGE_LIMIT 6 they were 0.85 / 0.9 x UQ_LIMIT = 2.55 / 2.7 V;
// raising VOLTAGE_LIMIT to 12 must not double them (current x2, heat x4). Roll 3.0: 2.7 V could not lift the camera
// past ~0 deg roll (2026-12-07). More torque: h / H at run time (up to UQ_LIMIT), check motor temperature first.
#define PITCH_UHOLD_V   3.5f    // 2026-12-07: 2.55 left only ~2 deg to the slip limit with this camera (test)
#define ROLL_UHOLD_V    3.0f

#define FIELD_RATE_DPS  120.0f      // max field speed (deg/s); 360 kicked the roll arm into a slip on a 10 deg step
#define FIELD_SLIP_DEG  20.0f       // field vs motor angle (from the IMUs) beyond this = slipped: re-lock on the rotor
#define FIELD_I_LIMIT   90.0f       // integral clamp (deg)
#define FIELD_TEST_E    (30.0f * DEG2RAD)   // boot direction test step (electrical rad) = 4.3 deg mechanical
#define OPEN_LOOP_UQ    2.25f               // mode 1 voltage (V); [gimbal] was 0.75 x UQ_LIMIT with VOLTAGE_LIMIT 6

// ==================================================================
// Camera IMU in the gimbal level frame: level = SCALE * (raw - OFFSET)
//   OFFSET = IMU angle when actually level (mounting), SCALE fitted against an encoder (2026-11-29)
//   MIN / MAX = motor range relative to the base (deg), mode 6 commands are clamped to it
// ==================================================================
#define IMU_PITCH_OFFSET_DEG  -3.228f
#define IMU_PITCH_SCALE       1.1144f
#define PITCH_MIN_DEG         -180.0f
#define PITCH_MAX_DEG         180.0f

#define IMU_ROLL_OFFSET_DEG   -2.524f
#define IMU_ROLL_SCALE        1.0916f
#define ROLL_MIN_DEG          -90.0f
#define ROLL_MAX_DEG          90.0f

typedef struct {
    int   mode ;                    // 0 / 1 / 2 / 6, see above
    float target ;                  // deg, camera target (0 = level), mode 6
    float kp, ki, kd ;              // deg/deg, 1/s, s
    float kff ;                     // base feedforward: 0 off, 1 on, -1 if the base IMU sign is wrong
    float uhold ;                   // V, hold voltage (motor always energized in mode 6)
    float cmd, now ;                // deg: motor angle command, field held now (follows cmd, rate limited)
    float dir, e0 ;                 // boot calibration: direction (+-1), electrical offset (rad)
    bool  ready ;                   // boot calibration passed, mode 6 allowed
    bool  slip_check ;              // slip detection on: only with a working base IMU (motor = cam - base)
    uint32_t slips ;                // re-locks after a slip
    float min_deg, max_deg ;        // motor range relative to the base (deg)
    float ol_speed, ol_angle ;      // mode 1: field speed (rad/s mechanical), field angle (rad)
    volatile float *imu, *base ;    // camera / base IMU angle of this axis (deg, gimbal frame)
    void (*phase)(float Uq, float Ud, float angle_el) ;     // setPhaseVoltage / setPhaseVoltage_roll
    void (*pwm)(float Uu, float Uv, float Uw) ;             // setPwm / setPwm_roll (mode 2)
    // loop state
    int   last_mode ;
    float integ, last_cam ;
    uint64_t last_us, drive_us ;
} axis_t ;

extern axis_t axis_pitch, axis_roll ;
// camera / base IMU angles (deg, gimbal frame), written by the drive task from the IMU samples
extern volatile float imu_pitch, imu_roll, base_pitch, base_roll ;

float Mech2ElecAngle (float mech_angle) ;
float Normalize_Angle (float angle) ;
float Wrap_PI (float angle) ;
float Wrap_180 (float deg) ;                  // angle difference wrapped to [-180, 180) deg
float Axis_Cam (const axis_t *a) ;            // camera angle (deg, 0 = level)
float Axis_Base (const axis_t *a) ;           // base angle (deg, 0 = level, 0 without a base IMU)
void  setPhaseVoltage (float Uq, float Ud, float angle_el) ;
void  setPhaseVoltage_roll (float Uq, float Ud, float angle_el) ;
void  Axis_Run (axis_t *a, bool imu_new) ;    // one drive tick; imu_new = a camera IMU sample arrived

#endif
