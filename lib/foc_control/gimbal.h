#pragma once
/**
 * Gimbal (pitch + roll, no encoders) as FreeRTOS tasks. gimbal_start() sets up the
 * neutral phase PWM and shared I2C0 bus once, before the owning image starts its scheduler.
 *
 * Tasks
 *   gim_init   once: IMU init (gyro bias, keep still ~3 s), boot calibration of both axes
 *              (any pose, no need to hold), then creates gim_imu / gim_drive and deletes itself
 *   gim_drive  1 kHz: queued commands -> mode 6 loop on each new IMU sample -> field / PWM update,
 *              data stream rows, status snapshot. The only task that changes the axes (foc.h).
 *   gim_imu    100 Hz: camera + base MPU6050 through the shared I2C mutex (i2c_bus.h) -> mailbox
 *   gim_log    prints the data stream rows (serial_log.py format)
 *
 * Commands (gimbal_command, from any task: console, network, ...), lowercase = pitch, UPPERCASE = roll
 *   f / F <deg>          constant-current stepping (mode 6), camera target (0 = level)
 *   d / D <kp> <ki> <kd> mode 6 PID
 *   b / B <kff>          base feedforward: 0 off, 1 on, -1 = base IMU sign wrong
 *   h / H <V>            hold voltage (0 - UQ_LIMIT)
 *   v / V <rad/s>        open-loop speed (mode 1, no feedback)
 *   p / P <u> <v> <w>    phase voltages directly (mode 2)
 *   s                    stop (release) both
 *   l <0-3>              data stream: 0 off, 1 pitch, 2 roll, 3 both (1 kHz per axis)
 */
#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

#ifndef GIMBAL_PRIO_DRIVE
#define GIMBAL_PRIO_DRIVE   (configMAX_PRIORITIES - 3)  // 1 kHz, ~30 us; just below the robot wheel loop (MAX-2)
#endif
#ifndef GIMBAL_PRIO_INIT
#define GIMBAL_PRIO_INIT    (tskIDLE_PRIORITY + 3)
#endif
#ifndef GIMBAL_PRIO_IMU
#define GIMBAL_PRIO_IMU     (tskIDLE_PRIORITY + 2)      // spins ~1 ms on the I2C every 10 ms: keep it low
#endif
#ifndef GIMBAL_PRIO_LOG
#define GIMBAL_PRIO_LOG     (tskIDLE_PRIORITY + 1)
#endif
// [gimbal] SMP builds (configUSE_CORE_AFFINITY 1): cores the gimbal tasks may run on.
// Core 0 with the wheel loop; the robot's comm + safety tasks own core 1.
#ifndef GIMBAL_CORE_MASK
#define GIMBAL_CORE_MASK    (1u << 0)
#endif

typedef struct {
    int      mode ;             // 0 released, 1 open loop, 2 manual, 6 stepping
    bool     ready ;            // boot calibration passed
    float    cam, base ;        // deg, camera / base angle of this axis (0 = level)
    float    cmd, held ;        // deg, motor angle command / field held now
    float    target ;           // deg
    float    kp, ki, kd, kff, uhold ;
    uint32_t slips ;
} gimbal_axis_status_t ;

typedef struct {
    bool     running ;          // boot calibration done, drive loop running
    gimbal_axis_status_t pitch, roll ;
    bool     cam_imu_ok, base_imu_ok ;      // most recent sample from each device
    uint32_t cam_errors, base_errors ;      // read errors since boot
    float    cam_accel_g, base_accel_g ;    // |a| of the last good sample (~1 at rest)
    uint32_t drive_hz, imu_hz ;             // loop rates over the last second
    int      log_axes ;
    uint32_t log_drop ;                     // data stream rows lost (printing too slow)
    uint32_t stack_free[3] ;                // words never used: drive, imu, log
} gimbal_status_t ;

void gimbal_start (void) ;                      // initialize hardware and create tasks before starting FreeRTOS
bool gimbal_command (const char *line) ;        // queue one command line; false = unknown / axis not ready / queue full
void gimbal_get_status (gimbal_status_t *s) ;   // latest snapshot (every 10 ms)
void gimbal_print_status (void) ;               // snapshot as text lines on stdout
