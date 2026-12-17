#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "hardware/i2c.h"
/**
 * Hunter Adams (vha3@cornell.edu)
 * 
 *
 */

// Driver internal to the IMU component, applications use imu.h. Pins / I2C settings in sensor_i2c.h
#include "imu.h"

// Fixed point data type
typedef signed int fix15 ;
#define multfix15(a,b) ((fix15)(((( signed long long)(a))*(( signed long long)(b)))>>16)) 
#define float2fix15(a) ((fix15)((a)*65536.0f)) // 2^16
#define fix2float15(a) ((float)(a)/65536.0f) 
#define int2fix15(a) ((a)<<16)
#define fix2int15(a) ((a)>>16)
#define divfix(a,b) ((fix15)(((( signed long long)(a) << 16 / (b)))))
// Parameter values
#define oneeightyoverpi 3754936
#define zeropt001 65
#define zeropt999 65470
#define zeropt01 655
#define zeropt99 64880
#define zeropt1 6553
#define zeropt9 58982

// Driver API
// Negative Pico I2C errors are preserved; these codes describe local failures.
#define MPU6050_ERROR_SHORT_TRANSFER (-1000)
#define MPU6050_ERROR_ID             (-1001)
#define MPU6050_ERROR_VERIFY         (-1002)
#define MPU6050_ERROR_NOT_CONFIGURED (-1003)

typedef struct {
    uint8_t address;          // Fixed 7-bit address of this device, also used during recovery.
    uint8_t who_am_i;         // Last responding device ID; MPU6050 reports 0x68.
    bool configured;         // Wake/configuration registers passed readback.
    uint32_t bus_hz;          // Actual clock returned by i2c_init().
    int last_error;           // Last failure; cleared by a successful raw sample.
    uint8_t last_register;    // Register involved in that failure.
} mpu6050_diag_t;

// One chip on one I2C bus. Build with MPU6050_DEVICE(); all state lives here.
typedef struct {
    i2c_inst_t *i2c;
    uint8_t sda, scl;
    uint32_t baud;
    mpu6050_diag_t diag;
} mpu6050_t;

#define MPU6050_DEVICE(bus, sda_pin, scl_pin, baud_hz, addr) \
    { .i2c = (bus), .sda = (sda_pin), .scl = (scl_pin), .baud = (baud_hz), \
      .diag = { .address = (addr) } }

// Per-device API (base IMU uses this; same semantics as the legacy calls below)
void mpu6050_dev_bus_init(mpu6050_t *d);
bool mpu6050_dev_who_am_i(mpu6050_t *d, uint8_t *id);
bool mpu6050_dev_reset(mpu6050_t *d);
bool mpu6050_dev_read_raw(mpu6050_t *d, fix15 accel[3], fix15 gyro[3]);
bool mpu6050_dev_read_temp(mpu6050_t *d, float *deg_c);

// Legacy single-device API: the main gimbal IMU on IMU_I2C (imu.c, calibration tool)
void mpu6050_bus_init(void) ;                               // mark as not configured (the shared bus is set up by i2c_bus_init)
bool mpu6050_who_am_i(uint8_t *id) ;                        // read camera identity at its assigned address
bool mpu6050_reset(void) ;                                 // wake-up + config with read-back check; no hardware reset of the chip
bool mpu6050_read_raw(fix15 accel[3], fix15 gyro[3]) ;
bool mpu6050_read_temp(float *deg_c) ;                      // chip temperature (deg C)
const mpu6050_diag_t *mpu6050_diagnostics(void);
