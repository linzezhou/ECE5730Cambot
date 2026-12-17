#pragma once

// Both devices share one 400 kHz I2C bus and one transaction mutex (i2c_bus.h).
// [gimbal] Robot build: I2C1 GP14/GP15, shared with the two VL6180 ToF sensors of comm/sensors.c
// (front 0x29, rear 0x30; their XSHUT lines use GP20/GP21). Bench build: I2C0 GP16/GP17.
#if GIMBAL_ROBOT_PINS
#define IMU_I2C      i2c1
#else
#define IMU_I2C      i2c0
#endif
#define IMU_I2C_BAUD 400000u
#define IMU_I2C_ADDR      0x68u  // camera: AD0 low
#define BASE_IMU_I2C_ADDR 0x69u  // base: AD0 high

#if GIMBAL_ROBOT_PINS
#define IMU_SDA_PIN 14u     // = VL6180_SDA_PIN (comm/sensors.h)
#define IMU_SCL_PIN 15u     // = VL6180_SCL_PIN
#else
// On the old bench PWM map, GP20/21 drive pitch phases.
#define IMU_SDA_PIN 16u
#define IMU_SCL_PIN 17u
#endif

#define BASE_IMU_I2C      IMU_I2C
#define BASE_IMU_SDA_PIN  IMU_SDA_PIN
#define BASE_IMU_SCL_PIN  IMU_SCL_PIN
#define BASE_IMU_I2C_BAUD IMU_I2C_BAUD
