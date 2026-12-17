#pragma once
#include <stdbool.h>
#include <stdint.h>
/**
 * Hunter Adams (vha3@cornell.edu)
 * 
 *
 */

// 组件内部驱动，应用请使用 imu.h。引脚 / I2C 配置见 imu.h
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
void mpu6050_bus_init(void) ;                               // 初始化 / 恢复 I2C 总线（含 SDA 解锁）
bool mpu6050_who_am_i(uint8_t *id) ;                        // 读 WHO_AM_I，正常为 0x68
void mpu6050_reset(void) ;
bool mpu6050_read_raw(fix15 accel[3], fix15 gyro[3]) ;
bool mpu6050_read_temp(float *deg_c) ;                      // 片内温度 (°C)