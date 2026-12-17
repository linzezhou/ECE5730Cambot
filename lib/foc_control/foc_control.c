/**
 * Gimbal firmware, standalone (FreeRTOS): the same gimbal tasks the robot firmware will run
 * (gimbal.c), plus a USB serial console and the boot pin check. Bench testing with serial_log.py.
 *
 * Boot: USB serial (waits up to 5 s for a terminal) -> pin check -> PWM (all phases HALF_V)
 *       -> shared I2C0 -> gimbal tasks -> scheduler. The gimbal init task then calibrates
 *       both axes (any pose, no need to hold) and holds the camera level (mode 6).
 * Console: one command per line, see gimbal.h; status every second and after each command.
 * PWM:  foc_pwm.c   control: foc.c   tasks: gimbal.c   I2C: i2c_bus.c   IMU: imu.c / base_imu.c
 * Pins follow GIMBAL_ROBOT_PINS in CMakeLists.txt, tables in foc_pwm.h / sensor_i2c.h.
 */
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/structs/powman.h"

#include "FreeRTOS.h"
#include "task.h"

#include "foc_pwm.h"
#include "sensor_i2c.h"
#include "gimbal.h"

// ==================================================================
// Boot pin check, before any I2C / PWM setup: what is electrically on each gimbal pin.
//   up / down = level with the internal pull-up / pull-down (the pin is driven low first, RP2350 E9):
//     1 / 0  floating: nothing connected (or the wire is on another pin)
//     1 / 1  pulled up from outside: I2C line of a powered module (its pull-up resistor)
//     0 / 0  held low: unpowered module, GND, or a motor driver input with a strong pull-down
//   short: each pin is driven low for a moment; any other pin that follows it is wired to it
// Expected: I2C pins 1/1 and no shorts; PWM pins 1/0 or 0/0 (driver input), no shorts.
// ==================================================================
static void pin_check (void) {
    const uint pins[] = { PWM_PITCH_U, PWM_PITCH_V, PWM_PITCH_W, PWM_ROLL_U, PWM_ROLL_V, PWM_ROLL_W,
                          IMU_SDA_PIN, IMU_SCL_PIN } ;
    const char *const names[] = { "pitch U", "pitch V", "pitch W", "roll U", "roll V", "roll W",
                                  "I2C SDA", "I2C SCL" } ;
    const int n = sizeof(pins) / sizeof(pins[0]) ;
    int up[32], down[32] ;
    for (int i = 0; i < n; i++) { gpio_init(pins[i]) ; gpio_set_dir(pins[i], GPIO_IN) ; gpio_pull_up(pins[i]) ; }
    sleep_ms(5) ;
    for (int i = 0; i < n; i++) up[i] = gpio_get(pins[i]) ;
    for (int i = 0; i < n; i++) {
        gpio_put(pins[i], 0) ; gpio_set_dir(pins[i], GPIO_OUT) ; sleep_us(100) ;
        gpio_pull_down(pins[i]) ; gpio_set_dir(pins[i], GPIO_IN) ;
    }
    sleep_ms(5) ;
    for (int i = 0; i < n; i++) down[i] = gpio_get(pins[i]) ;
    for (int i = 0; i < n; i++) gpio_pull_up(pins[i]) ;
    sleep_ms(5) ;
    printf("[pins] up/down: 1/0 floating, 1/1 pulled up outside (I2C module), 0/0 held low; short = wired to\r\n") ;
    for (int i = 0; i < n; i++) {
        char shorts[160] = "" ;
        gpio_put(pins[i], 0) ; gpio_set_dir(pins[i], GPIO_OUT) ; sleep_us(200) ;
        int self = gpio_get(pins[i]) ;          // driven low: 1 = tied hard to 3V3 (not via a pull-up) or pin damaged
        for (int j = 0; j < n; j++)
            if (j != i && up[j] && !gpio_get(pins[j])) {
                char t[8] ;
                snprintf(t, sizeof(t), " GP%u", pins[j]) ;
                strcat(shorts, t) ;
            }
        gpio_set_dir(pins[i], GPIO_IN) ; sleep_us(200) ;
        const char *what = (up[i] && !down[i]) ? "floating" : (up[i] && down[i]) ? "pulled up outside" :
                           (!up[i] && !down[i]) ? "held low" : "?" ;
        printf("[pins] GP%-2u %-8s %d/%d %-17s drive0 %s short:%s\r\n", pins[i], names[i], up[i], down[i],
               what, self ? "STUCK HIGH" : "ok", shorts[0] ? shorts : " none") ;
    }
    for (int i = 0; i < n; i++) gpio_disable_pulls(pins[i]) ;
}


// ==================================================================
// USB console: lines -> gimbal_command(); status every second
// ==================================================================
#define PROMPT "cmd (pitch lower / ROLL UPPER): f d b h v p | l s : "

static void console_task (void *arg) {
    char line[64];
    int n = 0;
    uint32_t last_us = time_us_32();
    printf(PROMPT);
    for (;;) {
        int ch;
        while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
            if (ch == '\r' || ch == '\n') {          // <enter> (ignore the second char of "\r\n")
                if (n == 0) continue;
                line[n] = 0;
                n = 0;
                printf("\r\n");
                if (!gimbal_command(line)) printf("unknown command / axis not calibrated: %s\r\n", line);
                else if (line[0] != 'l') {
                    vTaskDelay(pdMS_TO_TICKS(20));      // let the drive task apply it
                    gimbal_print_status();
                }
                printf(PROMPT);
            }
            else if (ch == 0x7f || ch == '\b') {      // <backspace>
                if (n > 0) { n--; printf("\b \b"); }
            }
            else if (n < (int)sizeof(line) - 1) {
                line[n++] = (char)ch;
                putchar(ch);
            }
        }
        if (time_us_32() - last_us >= 1000000u) {
            last_us += 1000000u;
            printf("\r\n");
            gimbal_print_status();
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// FreeRTOS hooks (FreeRTOSConfig.h); the robot firmware has its own in firmware/src/main.c
void vApplicationStackOverflowHook (TaskHandle_t task, char *name) {
    (void)task;
    panic("stack overflow: %s", name);
}
void vApplicationMallocFailedHook (void) {
    panic("malloc failed");
}
void vAssertCalled (const char *file, int line) {
    taskDISABLE_INTERRUPTS();
    panic("configASSERT failed: %s:%d", file, line);
}

// Why the chip (re)started: brown-out = supply dip (short on 3V3, power cable), RUN low = reset pin,
// watchdog / sys reset request = picotool reboot or a crash handler, POR = power on
static void print_reset_reason (void) {
    static const struct { uint32_t bit; const char *name; } bits[] = {
        { POWMAN_CHIP_RESET_HAD_POR_BITS, "power-on" },
        { POWMAN_CHIP_RESET_HAD_BOR_BITS, "BROWN-OUT (supply dip)" },
        { POWMAN_CHIP_RESET_HAD_RUN_LOW_BITS, "RUN pin low" },
        { POWMAN_CHIP_RESET_HAD_DP_RESET_REQ_BITS, "debugger" },
        { POWMAN_CHIP_RESET_HAD_RESCUE_BITS, "rescue" },
        { POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_ASYNC_BITS, "watchdog (powman async)" },
        { POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_BITS, "watchdog (powman)" },
        { POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_SWCORE_BITS, "watchdog (swcore)" },
        { POWMAN_CHIP_RESET_HAD_SWCORE_PD_BITS, "swcore power-down" },
        { POWMAN_CHIP_RESET_HAD_GLITCH_DETECT_BITS, "GLITCH detector" },
        { POWMAN_CHIP_RESET_HAD_HZD_SYS_RESET_REQ_BITS, "system reset request (picotool / software)" },
        { POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_PSM_BITS, "watchdog (psm)" },
    };
    uint32_t r = powman_hw->chip_reset;
    printf("[reset] 0x%08lx:", (unsigned long)r);
    for (unsigned i = 0; i < sizeof(bits) / sizeof(bits[0]); i++)
        if (r & bits[i].bit) printf(" %s;", bits[i].name);
    printf("\r\n");
}

int main (void) {
    stdio_init_all();
    // wait (up to 5 s) until a serial terminal is open, so the whole boot report is visible
    for (int i = 0; i < 500 && !stdio_usb_connected(); i++) sleep_ms(10);
    sleep_ms(500);
    print_reset_reason();
    pin_check();

    gimbal_start();
    xTaskCreate(console_task, "console", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);
    vTaskStartScheduler();
    panic("scheduler returned");
}
