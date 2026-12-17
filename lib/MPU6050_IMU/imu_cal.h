/**
 * IMU 组件 —— 标定专用接口（只给标定固件 imu_cal_tool.c 使用，主程序不要 include）
 *
 * 校正模型：
 *   a_cal = (a_raw - accel_bias) / accel_scale      （逐轴，单位 g）
 *   g_cal =  g_raw - gyro_bias(当前生效值)          （逐轴，单位 deg/s）
 *
 * 参数保存在 Flash 最后一个 4 KB 扇区，带 magic / 版本 / 长度 / CRC32 校验，
 * 再烧录其他程序的 uf2 不会覆盖这个扇区。
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "imu.h"

#define IMU_CAL_MAGIC    0x434D4955u   // "IUMC"
#define IMU_CAL_VERSION  1u

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t size;              // sizeof(imu_cal_t)，结构体变化时自动失效
    uint32_t save_count;        // 第几次保存
    float    accel_bias[3];     // g
    float    accel_scale[3];    // 无量纲，理想 1.0
    float    gyro_bias[3];      // deg/s，标定工具测得；开机若不静止则用它兜底
    float    temp_c;            // 保存陀螺零偏时的芯片温度 (°C)
    uint32_t flags;             // IMU_CAL_HAS_*
    uint32_t crc;               // 以上所有字段的 CRC32，必须放最后
} imu_cal_t;

#define IMU_CAL_HAS_ACCEL  (1u << 0)
#define IMU_CAL_HAS_GYRO   (1u << 1)

typedef enum {
    IMU_CAL_LOAD_OK = 0,
    IMU_CAL_LOAD_EMPTY,         // 扇区为空 / magic 不对（从未保存过）
    IMU_CAL_LOAD_BAD_VERSION,   // 版本或长度不符（固件结构体改过）
    IMU_CAL_LOAD_BAD_CRC,       // 数据损坏
    IMU_CAL_LOAD_BAD_RANGE,     // CRC 对但数值离谱
} imu_cal_load_t;

// ---- Flash 存储（imu_cal.c）----
void           imu_cal_defaults(imu_cal_t *c);      // 不校正
imu_cal_load_t imu_cal_load(imu_cal_t *c);          // 失败时 c 填为默认值
bool           imu_cal_save(imu_cal_t *c);          // 写入并回读校验
bool           imu_cal_erase(void);
const char    *imu_cal_load_str(imu_cal_load_t r);
void           imu_cal_print(const imu_cal_t *c);

// ---- 组件内部状态的访问（imu.c）----
imu_cal_t   *imu_cal_current(void);                 // 组件正在使用的参数（可修改，立即生效）
const float *imu_gyro_bias(void);                   // 当前生效的陀螺零偏
void         imu_set_gyro_bias(const float b[3]);

// ---- 原始 / 校正数据（imu.c）----
bool imu_read_raw(float a[3], float g[3]);          // 未校正
bool imu_read_cal(float a[3], float g[3]);          // 已校正（不经过滤波），含自动恢复与错误计数
void imu_apply(float a[3], float g[3]);             // 用当前参数原地校正

// 静止平均 n 次原始读数（间隔 period_ms），可选输出各轴标准差。返回成功样本数
int  imu_average_raw(int n, int period_ms,
                     float a_avg[3], float g_avg[3],
                     float a_std[3], float g_std[3]);
