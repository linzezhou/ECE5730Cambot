// buzzer.h - piezo buzzer alerts, non-blocking
//
// Wiring: one leg to BUZZER_PIN (GP22), the other to GND. A piezo disc has no polarity.
//
// The TDK piezo on the car is passive: it has no oscillator inside, so a DC level only
// clicks. It is driven with a 50 % PWM square wave near its resonance (2-4 kHz is loudest).
//
// GP22 is PWM slice 3, shared with GP6/GP7 (same frequency). Do not use GP6/GP7 for PWM.
#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifndef BUZZER_PIN
#define BUZZER_PIN 22        // GP22 = physical pin 29
#endif
#ifndef BUZZER_FREQ_HZ
#define BUZZER_FREQ_HZ 4000  // square-wave frequency for a passive piezo
#endif

typedef enum {
    BEEP_NONE = 0,
    BEEP_STARTUP,    // one short beep: boot, or recall started
    BEEP_BLOCKED,    // one beep: automatic reverse triggered
    BEEP_LINK_LOST,  // two beeps: link lost, recall gave up, or no BLE signal
    BEEP_REAR,       // three fast beeps: reversing into something
    BEEP_ARRIVED,    // short-short-long: recall arrived
} beep_t;

void buzzer_init(void);

// Play an alert, interrupting any alert in progress.
void buzzer_play(beep_t b);

// Repeating beep while reversing, until set back to false.
void buzzer_set_reversing(bool on);

// Call once per control period (20 ms).
void buzzer_update(uint32_t now_ms);
