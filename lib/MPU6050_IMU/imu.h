/**
 * IMU 组件（MPU6050 + 互补滤波）—— 主程序唯一需要 include 的头文件
 *
 *   imu_init()  I2C 初始化 + 传感器复位 + 读取 Flash 标定参数 + 开机陀螺零偏标定
 *   imu_read()  读一次传感器、更新滤波器，输出姿态角；需以固定周期调用（建议 100 Hz）
 *   imu_reset() 手动恢复总线并重新唤醒传感器（一般用不到，imu_read 会自动处理）
 *
 * 加速度计标定参数由标定固件 MPU6050_CAL 写入 Flash（见 imu_cal_tool.c）。
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

// ---- 硬件配置（可由应用目标的编译定义覆盖，独立固件保留以下默认值）----
#ifndef IMU_I2C
#define IMU_I2C        i2c1      // GP14/GP15 属于 I2C1（GP8/GP9 才是 I2C0）
#endif
#ifndef IMU_SDA_PIN
#define IMU_SDA_PIN    14        // 物理 pin 19
#endif
#ifndef IMU_SCL_PIN
#define IMU_SCL_PIN    15        // 物理 pin 20
#endif
#ifndef IMU_I2C_ADDR
#define IMU_I2C_ADDR   0x68      // AD0 接地 / 悬空；接高电平时为 0x69
#endif
#ifndef IMU_I2C_BAUD
#define IMU_I2C_BAUD   100000    // 100 kHz，长杜邦线更可靠
#endif

// ---- 算法配置 ----
#define IMU_FILTER_TAU 0.5f      // 互补滤波时间常数 (s)：越大越信陀螺，越小越信加速度计
#define IMU_VERBOSE    1         // 1 = imu_init() 通过串口打印启动报告

// 姿态角（度）。roll/pitch 有重力修正不漂移；yaw 只能陀螺积分，会慢慢漂
typedef struct {
    float roll;     // 绕 X 轴，[-180, 180]
    float pitch;    // 绕 Y 轴，[-90, 90]
    float yaw;      // 绕 Z 轴，开机为 0，不回绕
} imu_angles_t;

// 初始化，阻塞约 1.5 s（期间应保持静止）。传感器应答正常且滤波器取得首个有效样本时返回 true。
bool imu_init(void);

// 读传感器 + 更新滤波器，输出最新姿态角。
// 读失败返回 false，此时 out 仍为上一次的有效姿态（尚无有效样本时为 0）。
// 初始化失败后仍可继续调用，首次读成功时启动滤波器。dt 由组件内部计时。
bool imu_read(imu_angles_t *out);

// 手动恢复总线 + 重新唤醒传感器
void imu_reset(void);

// ---- 可选：运行状态与调试数据（只读）----
typedef struct {
    bool     sensor_ok;              // 初始化时 WHO_AM_I 正常
    bool     accel_cal;              // Flash 中有加速度计标定参数
    uint32_t i2c_errors;             // 累计读失败次数
    uint32_t recoveries;             // 累计自动恢复次数
    // 最近一次有效读数（已校正），以及各估计器的中间结果，便于对比 / 调试
    float    accel_g[3];             // g
    float    gyro_dps[3];            // deg/s
    float    roll_acc, pitch_acc;    // 仅加速度计算出的角度
    float    roll_gyro, pitch_gyro, yaw_gyro;   // 仅陀螺积分的角度
} imu_status_t;

const imu_status_t *imu_status(void);
