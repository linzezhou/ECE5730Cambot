/**
 * MPU6050 标定与稳定性测试固件（MPU6050_CAL）
 *
 * 串口菜单：
 *   1  六面标定加速度计（每面 5 s），确认后写入 Flash
 *   2  六面验证：用当前参数逐面测 |a|，自动识别朝上的面
 *   3  任意姿态模长测试：随意摆放多个角度，|a| 都应接近 1 g
 *   4  陀螺零偏标定（10 s），写入 Flash 作为日常固件的兜底值
 *   5  静态稳定性记录：长时间静止，每秒输出一行 CSV（含温度），结束时统计零漂与温漂
 *   6  实时查看校正后数据与互补滤波角度
 *   7  显示 Flash 中的参数    8  擦除 Flash 参数    9  I2C 硬件诊断
 *
 * 所有长时间操作都可以按 'q' 中止。
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/i2c.h"
#include "mpu6050.h"   // 菜单 4/5/9 直接读温度、做诊断
#include "imu_cal.h"

static const float RAD2DEG = 180.0f / 3.14159265f;
static const char  AXIS[3] = {'X', 'Y', 'Z'};
static const char *FACE[6] = {"+X up", "-X up", "+Y up", "-Y up", "+Z up", "-Z up"};

#define STILL_GYRO_STD_DPS 0.5f     // 采样期间陀螺标准差超过此值 → 认为在动

static imu_cal_t *cal;              // 组件正在使用的参数（修改后立即生效）

// ============================================================
//  串口输入工具
// ============================================================

static void flush_input(void) {
    while (getchar_timeout_us(0) != PICO_ERROR_TIMEOUT) {}
}

// 非阻塞检查是否按了 q
static bool quit_pressed(void) {
    int ch = getchar_timeout_us(0);
    return ch == 'q' || ch == 'Q';
}

// 阻塞等待一个按键（忽略回车换行）
static int wait_key(void) {
    while (true) {
        int ch = getchar_timeout_us(100 * 1000);
        if (ch != PICO_ERROR_TIMEOUT && ch != '\r' && ch != '\n') return ch;
    }
}

// 等待回车（返回 true）或 q（返回 false）
static bool wait_enter_or_q(void) {
    flush_input();
    while (true) {
        int ch = getchar_timeout_us(100 * 1000);
        if (ch == '\r' || ch == '\n') return true;
        if (ch == 'q' || ch == 'Q') return false;
    }
}

// 读一行数字，直接回车返回默认值
static int read_int(int def) {
    char buf[12];
    int len = 0;
    flush_input();
    while (true) {
        int ch = getchar_timeout_us(100 * 1000);
        if (ch == PICO_ERROR_TIMEOUT) continue;
        if (ch == '\r' || ch == '\n') break;
        if (ch >= '0' && ch <= '9' && len < (int)sizeof(buf) - 1) {
            buf[len++] = (char)ch;
            putchar(ch);
        }
    }
    printf("\n");
    buf[len] = '\0';
    return len ? atoi(buf) : def;
}

static bool confirm(const char *question) {
    printf("%s [y/n] ", question);
    flush_input();
    int ch = wait_key();
    printf("%c\n", ch);
    return ch == 'y' || ch == 'Y';
}

static void save_and_report(void) {
    if (imu_cal_save(cal)) printf("Saved to flash (save #%lu), verified OK.\n", (unsigned long)cal->save_count);
    else                    printf("ERROR: flash write/verify failed!\n");
}

static float norm3(const float v[3]) {
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static float max3(const float v[3]) {
    return fmaxf(v[0], fmaxf(v[1], v[2]));
}

// ============================================================
//  1. 六面标定
// ============================================================
// 依次让六个面朝上静止放置，每面平均 1000 × 5 ms。
// 对每个轴取 6 个姿态中的最大值 (≈+1g) 和最小值 (≈-1g)：
//   bias  = (max + min) / 2,  scale = (max - min) / 2
// 取极值而非按顺序取，即使放置顺序弄错也能算对。
static void menu_six_position_cal(void) {
    float amax[3] = {-10.0f, -10.0f, -10.0f};
    float amin[3] = { 10.0f,  10.0f,  10.0f};

    printf("\n=== 6-position accel calibration (5 s per face, 'q' to abort) ===\n");
    printf("Tip: lean the board against a flat, level surface for each face.\n");
    for (int f = 0; f < 6; f++) {
        printf("[%d/6] Place board %s, keep still, press Enter...\n", f + 1, FACE[f]);
        if (!wait_enter_or_q()) { printf("Aborted, nothing changed.\n"); return; }

        float a[3], g[3], a_std[3], g_std[3];
        int n = imu_average_raw(1000, 5, a, g, a_std, g_std);
        printf("      raw a=(%+.4f, %+.4f, %+.4f) g  noise=(%.4f, %.4f, %.4f)  %d samples\n",
               a[0], a[1], a[2], a_std[0], a_std[1], a_std[2], n);
        if (n < 500 || max3(g_std) > STILL_GYRO_STD_DPS) {
            printf("      board moved or too many I2C errors (gyro std %.2f dps), redo this face\n",
                   max3(g_std));
            f--;
            continue;
        }
        for (int k = 0; k < 3; k++) {
            if (a[k] > amax[k]) amax[k] = a[k];
            if (a[k] < amin[k]) amin[k] = a[k];
        }
    }

    float bias[3], scale[3];
    bool sane = true;
    for (int k = 0; k < 3; k++) {
        bias[k]  = (amax[k] + amin[k]) * 0.5f;
        scale[k] = (amax[k] - amin[k]) * 0.5f;
        printf("  axis %c: max=%+.4f min=%+.4f -> bias=%+.5f g  scale=%.5f\n",
               AXIS[k], amax[k], amin[k], bias[k], scale[k]);
        if (scale[k] < 0.8f || scale[k] > 1.2f) {
            printf("  WARNING: %c scale looks wrong (expect ~1.0). Did every face really get measured?\n", AXIS[k]);
            sane = false;
        }
    }
    if (!sane) { printf("Result rejected, nothing saved.\n"); return; }

    if (confirm("Save these accel parameters to flash?")) {
        for (int k = 0; k < 3; k++) { cal->accel_bias[k] = bias[k]; cal->accel_scale[k] = scale[k]; }
        cal->flags |= IMU_CAL_HAS_ACCEL;
        save_and_report();
    } else {
        printf("Not saved.\n");
    }
}

// ============================================================
//  2. 六面验证（用当前参数）
// ============================================================
static void menu_six_face_verify(void) {
    float res[6][3];
    float nrm[6];
    bool  done[6] = {false};

    printf("\n=== 6-face verification with current parameters ===\n");
    printf("Put any face up, keep still, press Enter. 'q' to finish.\n");
    while (true) {
        if (!wait_enter_or_q()) break;
        float raw[3], g[3], g_std[3];
        int n = imu_average_raw(600, 5, raw, g, NULL, g_std);
        if (n < 300 || max3(g_std) > STILL_GYRO_STD_DPS) {
            printf("  board moved / I2C errors, try again\n");
            continue;
        }
        float a[3] = {raw[0], raw[1], raw[2]}, dummy[3] = {0};
        imu_apply(a, dummy);
        float m = norm3(a);

        int ax = 0;   // 朝上的面：绝对值最大的轴
        for (int k = 1; k < 3; k++) if (fabsf(a[k]) > fabsf(a[ax])) ax = k;
        int face = 2 * ax + (a[ax] < 0.0f ? 1 : 0);
        float tilt = acosf(fminf(fabsf(a[ax]) / m, 1.0f)) * RAD2DEG;

        for (int k = 0; k < 3; k++) res[face][k] = a[k];
        nrm[face] = m;
        done[face] = true;
        printf("  %s  a=(%+.4f, %+.4f, %+.4f) |a|=%.4f %s  tilt=%.1f deg%s\n",
               FACE[face], a[0], a[1], a[2], m,
               fabsf(m - 1.0f) <= 0.02f ? "PASS" : "FAIL", tilt,
               tilt > 5.0f ? "  (axis not vertical!)" : "");
    }

    printf("\n---- summary ----\n");
    int cnt = 0, pass = 0;
    for (int f = 0; f < 6; f++) {
        if (!done[f]) { printf("  %s  (not measured)\n", FACE[f]); continue; }
        cnt++; if (fabsf(nrm[f] - 1.0f) <= 0.02f) pass++;
        printf("  %s  |a|=%.4f\n", FACE[f], nrm[f]);
    }
    for (int k = 0; k < 3; k++) {
        if (!done[2 * k] || !done[2 * k + 1]) continue;
        float off = (res[2 * k][k] + res[2 * k + 1][k]) * 0.5f;
        float sce = (res[2 * k][k] - res[2 * k + 1][k]) * 0.5f - 1.0f;
        printf("  axis %c: residual offset=%+.4f g  scale error=%+.2f%%\n", AXIS[k], off, sce * 100.0f);
    }
    printf("  %d/6 measured, %d pass (|a| within 1 +/- 0.02 g)\n", cnt, pass);
}

// ============================================================
//  3. 任意姿态模长测试
// ============================================================
// 静止时无论什么姿态，校正后 |a| 都应为 1 g。这个测试不依赖放得准不准，
// 最能反映标定的整体质量。
static void menu_random_pose_test(void) {
    printf("\n=== Random-pose |a| test ===\n");
    printf("Hold the board still at any angle (try many different ones), press Enter. 'q' to finish.\n");
    int cnt = 0;
    float worst = 0.0f, sum = 0.0f, sum2 = 0.0f;
    while (true) {
        if (!wait_enter_or_q()) break;
        float raw[3], g[3], g_std[3];
        int n = imu_average_raw(400, 5, raw, g, NULL, g_std);
        if (n < 200 || max3(g_std) > STILL_GYRO_STD_DPS) {
            printf("  board moved / I2C errors, try again\n");
            continue;
        }
        float a[3] = {raw[0], raw[1], raw[2]}, dummy[3] = {0};
        imu_apply(a, dummy);
        float m = norm3(a), err = m - 1.0f;
        float roll = atan2f(a[1], a[2]) * RAD2DEG;
        float pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD2DEG;
        cnt++; sum += err; sum2 += err * err;
        if (fabsf(err) > fabsf(worst)) worst = err;
        printf("  #%d roll=%+7.1f pitch=%+6.1f  |a|=%.4f  err=%+.4f g\n", cnt, roll, pitch, m, err);
    }
    if (cnt == 0) return;
    float mean = sum / cnt, rms = sqrtf(sum2 / cnt);
    printf("\n  %d poses: mean err=%+.4f g  rms=%.4f g  worst=%+.4f g\n", cnt, mean, rms, worst);
    printf("  verdict: %s\n", fabsf(worst) <= 0.01f ? "EXCELLENT (<=0.01 g)" :
                              fabsf(worst) <= 0.02f ? "GOOD (<=0.02 g)" :
                                                      "POOR -> redo 6-position calibration");
}

// ============================================================
//  4. 陀螺零偏标定
// ============================================================
static void menu_gyro_bias(void) {
    printf("\n=== Gyro bias calibration (10 s) ===\n");
    printf("Put the board down, don't touch the table, press Enter ('q' to abort)...\n");
    if (!wait_enter_or_q()) return;

    float t0 = 0.0f, t1 = 0.0f;
    mpu6050_read_temp(&t0);
    float a[3], g[3], g_std[3];
    int n = imu_average_raw(2000, 5, a, g, NULL, g_std);
    mpu6050_read_temp(&t1);

    printf("  bias=(%+.3f, %+.3f, %+.3f) dps  noise=(%.3f, %.3f, %.3f) dps  temp=%.1f C  %d samples\n",
           g[0], g[1], g[2], g_std[0], g_std[1], g_std[2], (t0 + t1) * 0.5f, n);
    if (n < 1000 || max3(g_std) > STILL_GYRO_STD_DPS) {
        printf("  board moved or too many I2C errors, not saved\n");
        return;
    }
    if (confirm("Save gyro bias to flash?")) {
        for (int k = 0; k < 3; k++) cal->gyro_bias[k] = g[k];
        cal->temp_c = (t0 + t1) * 0.5f;
        cal->flags |= IMU_CAL_HAS_GYRO;
        imu_set_gyro_bias(g);              // 立即生效
        save_and_report();
    }
}

// ============================================================
//  5. 静态稳定性记录（CSV）
// ============================================================
// 每秒平均约 100 个样本输出一行 CSV，可复制到电脑上画图 / 算 Allan 方差。
// 结束时统计：
//   - 1 秒均值的标准差（低频噪声）
//   - 零漂：最后 1 分钟均值 - 最初 1 分钟均值
//   - 陀螺零偏对温度的线性斜率 (dps/°C)
//   - I2C 错误率
#define WIN 60   // 首/末窗口长度（秒）

static void menu_stability_log(void) {
    printf("\n=== Static stability log ===\n");
    printf("Duration in minutes [default 10]: ");
    int minutes = read_int(10);
    if (minutes < 1) minutes = 1;
    int total_s = minutes * 60;
    printf("Logging %d min. Keep the board still. 'q' stops early.\n", minutes);
    printf("Tip: start right after power-on to capture warm-up drift.\n\n");
    printf("CSV,t_s,temp_c,ax,ay,az,gx,gy,gz,amag,i2c_err\n");

    const imu_status_t *ist = imu_status();
    uint32_t err0 = ist->i2c_errors, rec0 = ist->recoveries;
    double s[6] = {0}, s2[6] = {0};            // 1 秒均值的累计（6 轴）
    double first[6] = {0};                     // 最初 WIN 秒的累计
    float  ring[WIN][6];                       // 最后 WIN 秒的环形缓冲
    double st = 0, st2 = 0, stg[3] = {0};      // 温度回归
    double tmin = 1e9, tmax = -1e9;
    int secs = 0;

    absolute_time_t next = get_absolute_time();
    while (secs < total_s && !quit_pressed()) {
        double acc[6] = {0};
        int ok = 0;
        for (int i = 0; i < 100; i++) {         // 100 × 10 ms = 1 s
            float a[3], g[3];
            if (imu_read_cal(a, g)) {      // 校正后的原始数据，不经过滤波
                for (int k = 0; k < 3; k++) { acc[k] += a[k]; acc[3 + k] += g[k]; }
                ok++;
            }
            next = delayed_by_ms(next, 10);
            sleep_until(next);
        }
        if (ok == 0) { printf("# second %d: no valid samples\n", secs); continue; }

        float m[6];
        for (int k = 0; k < 6; k++) m[k] = (float)(acc[k] / ok);
        float temp = 0.0f;
        mpu6050_read_temp(&temp);
        float amag = norm3(m);

        printf("CSV,%d,%.2f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%lu\n",
               secs, temp, m[0], m[1], m[2], m[3], m[4], m[5], amag, (unsigned long)(ist->i2c_errors - err0));

        for (int k = 0; k < 6; k++) {
            s[k] += m[k]; s2[k] += (double)m[k] * m[k];
            if (secs < WIN) first[k] += m[k];
            ring[secs % WIN][k] = m[k];
        }
        st += temp; st2 += (double)temp * temp;
        for (int k = 0; k < 3; k++) stg[k] += (double)temp * m[3 + k];
        if (temp < tmin) tmin = temp;
        if (temp > tmax) tmax = temp;
        secs++;
    }

    if (secs < 2) { printf("Too short, no statistics.\n"); return; }

    const char *name[6] = {"ax", "ay", "az", "gx", "gy", "gz"};
    const char *unit[6] = {"g", "g", "g", "dps", "dps", "dps"};
    int wf = secs < WIN ? secs : WIN;           // 窗口实际长度
    printf("\n---- statistics over %d s (%.1f min) ----\n", secs, secs / 60.0f);
    printf("  temperature: %.1f .. %.1f C (delta %.1f C)\n", tmin, tmax, tmax - tmin);
    for (int k = 0; k < 6; k++) {
        double mean = s[k] / secs;
        double sd = sqrt(fmax(s2[k] / secs - mean * mean, 0.0));
        double last = 0;
        for (int i = 0; i < wf; i++) last += ring[i][k];
        double drift = last / wf - first[k] / wf;
        printf("  %s: mean=%+.5f  std(1s)=%.5f  drift(last-first %ds)=%+.5f %s\n",
               name[k], mean, sd, wf, drift, unit[k]);
    }
    // 陀螺零偏-温度线性回归：slope = cov(T,g) / var(T)
    double tm = st / secs, tvar = st2 / secs - tm * tm;
    if (tmax - tmin >= 1.0) {
        for (int k = 0; k < 3; k++) {
            double gm = s[3 + k] / secs;
            double slope = (stg[k] / secs - tm * gm) / tvar;
            printf("  g%c temp slope = %+.4f dps/C\n", AXIS[k], slope);
        }
    } else {
        printf("  temperature changed < 1 C, temp slope not computed\n");
    }
    printf("  I2C: %lu errors, %lu recoveries (%.1f errors/hour)\n",
           (unsigned long)(ist->i2c_errors - err0), (unsigned long)(ist->recoveries - rec0),
           (ist->i2c_errors - err0) * 3600.0f / secs);
}

// ============================================================
//  6. 实时查看
// ============================================================
static void menu_live_view(void) {
    printf("\n=== Live view (2 Hz), 'q' to stop ===\n");
    imu_angles_t ang;
    absolute_time_t next = get_absolute_time();
    int count = 0;
    while (!quit_pressed()) {
        imu_read(&ang);                   // 和日常固件走同一条路径：读 + 校正 + 滤波
        if (++count >= 50) {
            count = 0;
            const imu_status_t *st = imu_status();
            const float *a = st->accel_g, *g = st->gyro_dps;
            printf("a=(%+.3f, %+.3f, %+.3f) |a|=%.3f  g=(%+.2f, %+.2f, %+.2f)  roll=%+7.2f pitch=%+7.2f yaw=%+7.2f  err=%lu\n",
                   a[0], a[1], a[2], norm3(a), g[0], g[1], g[2], ang.roll, ang.pitch, ang.yaw,
                   (unsigned long)st->i2c_errors);
        }
        next = delayed_by_ms(next, 10);
        sleep_until(next);
    }
}

// ============================================================
//  9. I2C 硬件诊断
// ============================================================
static void menu_i2c_diag(void) {
    printf("\n=== I2C diagnostics (SDA=GP%d, SCL=GP%d) ===\n", IMU_SDA_PIN, IMU_SCL_PIN);
    i2c_deinit(IMU_I2C);

    // 空闲电平：上拉时应为 1
    gpio_init(IMU_SDA_PIN);  gpio_set_dir(IMU_SDA_PIN, GPIO_IN);  gpio_pull_up(IMU_SDA_PIN);
    gpio_init(IMU_SCL_PIN);  gpio_set_dir(IMU_SCL_PIN, GPIO_IN);  gpio_pull_up(IMU_SCL_PIN);
    sleep_ms(10);
    printf("  idle (pull-up):   SDA=%d SCL=%d  (both should be 1; 0 = shorted to GND)\n",
           gpio_get(IMU_SDA_PIN), gpio_get(IMU_SCL_PIN));

    // 下拉测试：模块板载上拉远强于内部下拉，连接正常仍读到 1
    gpio_pull_down(IMU_SDA_PIN);
    gpio_pull_down(IMU_SCL_PIN);
    sleep_ms(10);
    printf("  pull-down test:   SDA=%d SCL=%d  (1 = module connected & powered)\n",
           gpio_get(IMU_SDA_PIN), gpio_get(IMU_SCL_PIN));

    mpu6050_bus_init();
    printf("  bus scan:");
    int found = 0;
    for (int addr = 0x08; addr < 0x78; addr++) {
        uint8_t dummy;
        if (i2c_read_timeout_us(IMU_I2C, addr, &dummy, 1, false, 5000) >= 0) {
            printf(" 0x%02X", addr);
            found++;
        }
    }
    printf(found ? "\n" : " none found\n");

    uint8_t id = 0;
    bool ok = mpu6050_who_am_i(&id);
    printf("  WHO_AM_I: %s 0x%02X (expect 0x68)\n", ok ? "read" : "FAILED", id);
    float t;
    if (mpu6050_read_temp(&t)) printf("  chip temperature: %.1f C\n", t);
    mpu6050_reset();
}

// ============================================================

static void print_menu(void) {
    printf("\n========== MPU6050 CAL TOOL ==========\n");
    printf("  1  6-position accel calibration (save to flash)\n");
    printf("  2  6-face verification\n");
    printf("  3  random-pose |a| test\n");
    printf("  4  gyro bias calibration (save to flash)\n");
    printf("  5  static stability log (CSV, long)\n");
    printf("  6  live view\n");
    printf("  7  show flash parameters\n");
    printf("  8  erase flash parameters\n");
    printf("  9  I2C diagnostics\n");
    printf("select: ");
}

int main() {
    stdio_init_all();
    while (!stdio_usb_connected()) sleep_ms(100);   // 等串口助手连上
    sleep_ms(200);
    printf("\n=== MPU6050 calibration firmware ===\n");

    if (!imu_init())                      // 同时读取 Flash 参数并标定开机陀螺零偏
        printf("Sensor not responding, try menu 9.\n");
    cal = imu_cal_current();
    imu_cal_load_t lr;

    while (true) {
        print_menu();
        flush_input();
        int ch = wait_key();
        printf("%c\n", ch);
        switch (ch) {
            case '1': menu_six_position_cal(); break;
            case '2': menu_six_face_verify();  break;
            case '3': menu_random_pose_test(); break;
            case '4': menu_gyro_bias();        break;
            case '5': menu_stability_log();    break;
            case '6': menu_live_view();        break;
            case '7': {
                const float *gb = imu_gyro_bias();
                lr = imu_cal_load(cal);           // 重新从 Flash 读取
                printf("flash: %s\n", imu_cal_load_str(lr));
                imu_cal_print(cal);
                printf("  active gyro bias (this boot) = (%+.3f, %+.3f, %+.3f) dps\n", gb[0], gb[1], gb[2]);
                break;
            }
            case '8':
                if (confirm("Erase calibration from flash?")) {
                    printf(imu_cal_erase() ? "Erased.\n" : "ERROR: erase failed\n");
                    imu_cal_defaults(cal);
                }
                break;
            case '9': menu_i2c_diag();         break;
            default:  printf("unknown option\n"); break;
        }
    }
}
