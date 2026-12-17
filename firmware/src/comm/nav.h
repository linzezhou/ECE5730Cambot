#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "odometry.h"

// ---- tuning ----
#define NAV_SPEED_MPS       0.30f   // driving speed
#define NAV_TURN_W          1.2f    // max turn rate in place (rad/s)
#define NAV_HEADING_TOL     0.10f   // turn done within ~6 deg
#define NAV_LEG_M           0.60f   // one leg; shorter legs drown in RSSI noise
#define NAV_SETTLE_MS       300     // wait after stopping before sampling
#define NAV_SAMPLE_MS       1500    // average raw RSSI over this window
#define NAV_ARRIVE_M        0.80f   // estimated distance that counts as arrived
#define NAV_NEAR_M          1.00f   // [fix] blocked ahead within this distance (and a trusted estimate) counts as arrived
#define NAV_FRONT_MM        250     // start avoiding at 30 cm (safety acts at 10 cm)
#define NAV_FRONT_N         2       // [fix] consecutive near MEASUREMENTS (new readings only) before avoiding
#define NAV_SIDE_CLEAR_MM   400     // right side farther than this: obstacle passed
#define NAV_FOLLOW_MAX_M    1.50f   // give up following after this distance, re-measure
#define NAV_STUCK_MS        1000    // progress check window
#define NAV_STUCK_M         0.03f   // moved less than this in the window -> stuck
#define NAV_ESCAPE_MS       800     // back-up time when stuck
#define NAV_RSSI_STALE_MS   1000    // RSSI older than this counts as no signal
#define NAV_MAX_MS          180000  // give up after 3 minutes
#define NAV_TRUST_M  1.0f  

typedef enum {
    NAV_OFF       = 0,   // manual driving
    NAV_MEASURE   = 1,   // stopped, averaging RSSI
    NAV_TURN      = 2,   // turning in place to target heading
    NAV_DRIVE     = 3,   // driving one leg
    NAV_FOLLOW    = 4,   // following an obstacle on the right
    NAV_ESCAPE    = 5,   // stuck: backing up
    NAV_PAUSED    = 6,   // safety layer busy (BACKING / HOLD)
    NAV_ARRIVED   = 7,   // arrived, stopped
    NAV_NO_SIGNAL = 8,   // no (fresh) RSSI, waiting
    NAV_GIVE_UP   = 9,   // timed out
} nav_state_t;

// Inputs for one control period
typedef struct {
    odom_pose_t pose;          // from odom_get_pose()
    bool     rssi_ok;          // RSSI available (BLE connected)
    uint32_t rssi_age_ms;      // time since the last RSSI reading (staleness only)
    uint32_t rssi_t_ms;        // [fix] timestamp of that reading: a new value = a new sample
    float    rssi_raw;         // latest raw RSSI (averaged in MEASURE, fed to the EKF)
    bool     front_ok;         // front range valid
    uint16_t front_mm;         // fused front range
    bool     right_ok;         // right range valid
    uint16_t right_mm;         // right range
    bool     front_new;        // [fix] front_mm is a new measurement this period
    bool     safety_busy;      // safety is auto-reversing (BACKING); in HOLD nav keeps running
} nav_input_t;

typedef struct {
    nav_state_t state;
    nav_state_t resume;        // state to go back to after PAUSED
    uint32_t t_start;          // when nav started
    uint32_t t_state;          // when the current state was entered
    // MEASURE
    float    sum;
    uint32_t n;
    float    last_meas;        // last averaged RSSI (debug)
    // TURN / DRIVE / FOLLOW
    float    target_th;        // heading to turn to (rad)
    nav_state_t after_turn;    // state to enter when the turn is done
    float    leg_x0, leg_y0;   // where the current leg / follow started
    uint8_t  near_n;           // consecutive near front readings
    // stuck detection
    float    chk_x, chk_y;     // pose at the start of the progress window
    uint32_t t_chk;
    // statistics
    uint16_t legs, turns, avoids, stucks;
} nav_t;

void nav_init(nav_t *n);
void nav_start(nav_t *n, uint32_t now_ms);
void nav_stop(nav_t *n);
bool nav_active(const nav_t *n);
const char *nav_state_name(nav_state_t s);

void nav_step(nav_t *n, uint32_t now_ms, const nav_input_t *in, float *v, float *w);

// [web] Read-only view of the phone estimate (printing / web page).
#include "ekf.h"
const ekf_t *nav_ekf(void);
