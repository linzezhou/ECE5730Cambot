// safety_logic.h - link-timeout stop and collision avoidance, as a pure state machine.
// No hardware access, so it is unit-tested on a PC (tests/test_safety.c).
//
//   NORMAL  --(moving forward and obstacle < 20 cm, seen twice)-->  BACKING
//   BACKING --(after 0.5 s of reversing)-->                         HOLD
//   HOLD    --(obstacle > 28 cm)-->                                 NORMAL
//   any     --(no command for 200 ms)-->                            TIMEOUT --(command)--> NORMAL
//
// In HOLD the car may not go forward, but it may turn in place or reverse, so the
// driver can steer away from the obstacle.
#pragma once
#include <stdint.h>
#include <stdbool.h>

// ---- tuning ----
#define SAFE_CMD_TIMEOUT_MS   200    // stop if no command for this long
#define SAFE_OBST_MM          100    // closer than this counts as "about to hit"
#define SAFE_CLEAR_MM         180    // must be farther than this to clear (hysteresis)
#define SAFE_CONFIRM_N        3     // consecutive near readings required (noise rejection)
#define SAFE_BACK_SPEED_MPS   0.15f  // reverse speed
#define SAFE_BACK_MS          500    // reverse duration
#define SAFE_SLOW_START_MM    500
#define SAFE_SLOW_STOP_MM     100
#define SAFE_MISS_COUNT       5

typedef enum {
    SAFE_NORMAL  = 0,  // follow the command
    SAFE_BACKING = 1,  // obstacle detected, reversing automatically
    SAFE_HOLD    = 2,  // obstacle still there: no forward motion, turning/reversing allowed
    SAFE_TIMEOUT = 3,  // link lost: stopped
} safe_state_t;

typedef struct {
    safe_state_t state;
    uint32_t last_cmd_ms;
    bool     ever_got_cmd;
    float    cmd_v, cmd_w;       // latest command
    uint32_t back_start_ms;
    uint8_t  near_count; 
    uint8_t  miss_count;        // consecutive near readings
    bool     obstacle;           // debounced obstacle flag
    bool     sensor_ok;
    uint16_t dist_mm;
    bool     sample_new;         // [fix] set by the caller: this reading is a new measurement
} safety_t;

void safety_init(safety_t *s);

// Call whenever a valid command arrives.
void safety_on_cmd(safety_t *s, float v, float w, uint32_t now_ms);

// [fix] User pressed STOP: abort an automatic reverse in progress (call after safety_on_cmd).
void safety_stop(safety_t *s);

// Call once per control period. sensor_ok = false means no valid range this time
// (treated as "nothing ahead"). Writes the speed that is safe to apply.
void safety_step(safety_t *s, uint32_t now_ms, bool sensor_ok, uint16_t dist_mm,
                 float *out_v, float *out_w);
