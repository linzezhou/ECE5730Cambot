/**
 * Base IMU (second MPU6050): angle of the base / mounting surface relative to gravity
 *
 *   Wiring: I2C0, 400 kHz, pins in sensor_i2c.h
 *     GIMBAL_ROBOT_PINS 1 (robot pin map): SDA GP20 SCL GP21; on the robot board this is the robot's own MPU6050, recalibrate BASE_IMU_*
 *     GIMBAL_ROBOT_PINS 0 (old wiring): separate base MPU6050, SDA GP16 SCL GP17
 *   base_imu_init()  wake-up + boot gyro bias calibration (blocks ~1.5 s, keep still); the bus is set up by i2c_bus_init()
 *   base_imu_read()  one read + filter update, call at a fixed rate (100 Hz, gimbal IMU task)
 *
 * Same filter as the camera IMU (imu_filter.c, IMU_FILTER_MAHONY etc. in imu.h).
 * No accelerometer calibration in flash (that sector belongs to the camera IMU): correct the mounting with BASE_IMU_*_OFFSET_DEG.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "imu.h"            // imu_angles_t, filter settings
#include "sensor_i2c.h"     // BASE_IMU_* pins

typedef struct {
    bool     sensor_ok;              // last WHO_AM_I was correct
    bool     configured;             // wake-up and config registers read back ok
    uint8_t  i2c_addr, who_am_i;
    uint8_t  last_i2c_register;
    int      last_i2c_error;         // 0 = ok; negative codes in mpu6050.h
    uint32_t bus_hz;
    uint32_t i2c_errors;             // failed reads (total)
    uint32_t recoveries;             // automatic recoveries (total)
    float    accel_g[3];             // last valid reading (only the gyro bias removed)
    float    gyro_dps[3];
    float    gyro_bias[3];           // gyro bias measured at boot (deg/s)
} base_imu_status_t;

// Init, blocks ~1.5 s. True when the sensor works and the filter started; after a failure base_imu_read keeps retrying.
bool base_imu_init(void);

// Read the sensor + update the filter. False on a failed read, out keeps the last valid value (0 before the first sample).
bool base_imu_read(imu_angles_t *out);

// Manual recovery + wake-up again (rarely needed, base_imu_read does it by itself)
void base_imu_reset(void);

const base_imu_status_t *base_imu_status(void);

// 0 = base IMU fully off: no I2C0 access, no boot calibration, base_imu_init/read return false (for debugging)
#define BASE_IMU_ENABLE  1

// Mounting offset: base_imu_read angles when the base is really level (subtracted in gimbal.c base_map)
// 2026-12-06 new base IMU (mounted like the camera IMU), raw with the base still: roll 1.38, pitch 3.67
// (old module 2026-12-01: roll 1.83, pitch 4.69)
#define BASE_IMU_ROLL_OFFSET_DEG   1.38f
#define BASE_IMU_PITCH_OFFSET_DEG  3.67f

// Axes / direction / scale: base angle to the gimbal frame
//   base_roll = ROLL_DIR * ROLL_SCALE * (raw_roll - ROLL_OFFSET)   (SWAP_AXES 1: raw roll / pitch swapped)
//   goal: with the motor locked, the camera IMU changes as much as the base tilts (same axis, same sign, 1:1)
// 2026-12-06 mode 6 disturbance data (logs/20261206_151245_base_fit): roll camera change = +1.086 x base reading (r 0.97);
// pitch with the old module's DIR -1: camera and base readings opposite, 11 false slip detections -> new module mounted like the camera, DIR +1
// [gimbal] 2026-12-07 robot fit (both motors locked in mode 2, robot tilted +-15..25 deg by hand, 3000 samples):
//   camera pitch change = -0.909 x base pitch - 0.05 x base roll (R2 0.86); camera roll = -0.793 x base roll + 0.08 x base pitch
//   (R2 0.97), with the bench settings below. Opposite sign on both axes, no swap -> DIR -1, SCALE x0.909 / x0.793.
//   The wrong sign made the feedforward double a base tilt and the slip check fire on every tilt.
#define BASE_IMU_SWAP_AXES    0         // 1 = base IMU mounted 90 deg rotated, roll / pitch swapped
#define BASE_IMU_ROLL_DIR     -1        // [gimbal] robot: base MPU6050 turned 180 deg vs the camera (was 1 on the bench)
#define BASE_IMU_PITCH_DIR    -1        // [gimbal] robot (was 1 on the bench: new module same as the camera IMU)
#define BASE_IMU_ROLL_SCALE   0.86f     // [gimbal] robot fit, bench was 1.08
#define BASE_IMU_PITCH_SCALE  0.84f     // [gimbal] robot fit, bench was 0.92 (logs/20261206_151650_base_fit2)
