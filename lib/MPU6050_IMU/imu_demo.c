/**
 * MPU6050 日常固件（MPU6050_IMU）—— VS Code 的 "Run Project" 默认烧录它
 *
 * 100 Hz 调用 imu_read() 更新姿态，2 Hz 串口打印：
 *   cal  : 校正后的加速度 / 角速度、|a|、I2C 错误与恢复次数   （来自 imu_status，调试用）
 *   acc  : 仅加速度计估计的 roll / pitch                      （调试用）
 *   gyro : 仅陀螺积分的 roll / pitch / yaw                    （调试用）
 *   comp : 互补滤波输出的姿态角 —— 这才是组件的正式输出
 *
 * 接线与滤波参数见 imu.h。标定参数由 MPU6050_CAL 固件写入 Flash。
 */
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "imu.h"

#define SAMPLE_PERIOD_MS 10     // 100 Hz 调用 imu_read
#define PRINT_EVERY      50     // 每 50 次打印一次 = 2 Hz
#define SHOW_DEBUG       1      // 0 = 只打印姿态角

int main() {
    stdio_init_all();
    while (!stdio_usb_connected()) sleep_ms(100);   // 等串口助手连上
    sleep_ms(200);
    printf("\n=== MPU6050 IMU ===\n");

    imu_init();   // 约 1.5 s，保持静止
    printf("\n");

    imu_angles_t ang;
    absolute_time_t next = get_absolute_time();
    int count = 0;

    while (true) {
        imu_read(&ang);

        if (++count >= PRINT_EVERY) {
            count = 0;
#if SHOW_DEBUG
            const imu_status_t *st = imu_status();
            const float *a = st->accel_g, *g = st->gyro_dps;
            printf("cal : a=(%.3f, %.3f, %.3f)g |a|=%.3f  g=(%.2f, %.2f, %.2f)dps  i2c_err=%lu  recover=%lu\n",
                   a[0], a[1], a[2], sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]),
                   g[0], g[1], g[2], (unsigned long)st->i2c_errors, (unsigned long)st->recoveries);
            printf("acc : roll=%8.2f  pitch=%8.2f  yaw=     N/A\n", st->roll_acc, st->pitch_acc);
            printf("gyro: roll=%8.2f  pitch=%8.2f  yaw=%8.2f\n", st->roll_gyro, st->pitch_gyro, st->yaw_gyro);
#endif
            printf("comp: roll=%8.2f  pitch=%8.2f  yaw=%8.2f\n\n", ang.roll, ang.pitch, ang.yaw);
        }

        // 绝对时间定时，避免打印耗时造成周期漂移
        next = delayed_by_ms(next, SAMPLE_PERIOD_MS);
        sleep_until(next);
    }
}
