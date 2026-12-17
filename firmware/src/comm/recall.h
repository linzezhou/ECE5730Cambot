// recall.h - "come to me": drive toward the phone using BLE signal strength, avoiding obstacles
//
// Pure logic, no hardware access; tested and simulated on a PC in tests/test_recall.c.
//
// RSSI says how far the phone is, not in which direction. So the car estimates the
// direction in which the signal gets stronger (the gradient) by moving and measuring:
//
//   1. Stop and average the raw RSSI for 1.5 s: that is the starting point.
//   2. Drive one leg (~0.6 m) and measure again: this gives the change along the heading.
//        clearly stronger   -> heading is good, drive another leg
//        otherwise          -> turn 90 deg (right, or left if the right side is blocked),
//                              drive a leg and measure: the change across the old heading
//   3. The two perpendicular changes form the gradient vector. Turn toward it, back to 2.
//
//   States: MEASURE (stopped, averaging) / DRIVE (one leg) / TURN (in place, timed) /
//           BYPASS (short leg after an avoidance turn)
//
// Obstacles ("blocked ahead -> go right; blocked on the right -> keep going"):
//   while driving, front < FRONT_MM: right clear -> turn right 90 deg, right blocked -> turn
//   left 90 deg; then a BYPASS leg, then start over from step 1.
//   Right side blocked but front clear: keep driving forward (follow the obstacle).
//   The safety state machine still runs on top (20 cm auto-reverse, rear guard, link timeout).
//
// Arrived: estimated distance < ARRIVE_M, or the front is blocked and the phone is within
// NEAR_M (the obstacle is most likely the person holding it).
// Gives up after MAX_MS. Waits in place while there is no RSSI (BLE not connected).
#pragma once
#include <stdint.h>
#include <stdbool.h>

// ---- tuning ----
#define RECALL_SPEED_MPS    0.20f   // driving speed
#define RECALL_TURN_W       1.2f    // turn rate in place (rad/s)
#define RECALL_TURN_SCALE   1.0f    // raise if real turns come out short, lower if too long
#define RECALL_LEG_MS       3000    // one leg (0.2 m/s * 3 s = 0.6 m); shorter legs drown in noise
#define RECALL_BYPASS_MS    1500    // leg after an avoidance turn
#define RECALL_SETTLE_MS    500     // wait after stopping before sampling
#define RECALL_SAMPLE_MS    1500    // average raw RSSI over this window (~15 readings)
#define RECALL_GOOD_DB      1.0f    // a leg that gains more than this keeps the heading
#define RECALL_MIN_TURN     0.35f   // don't bother turning less than ~20 deg
#define RECALL_ARRIVE_M     0.6f    // estimated distance that counts as arrived
#define RECALL_NEAR_M       1.2f    // blocked ahead within this distance also counts as arrived
#define RECALL_FRONT_MM     300     // start avoiding at 30 cm (the safety layer acts at 20 cm)
#define RECALL_FRONT_N      3       // consecutive near readings (x 20 ms) before avoiding
#define RECALL_MAX_MS       180000  // give up after 3 minutes

typedef enum {
    RC_OFF       = 0,   // manual driving
    RC_MEASURE   = 1,   // stopped, averaging RSSI
    RC_DRIVE     = 2,   // driving one leg
    RC_TURN      = 3,   // turning in place
    RC_BYPASS    = 4,   // short leg after an avoidance turn
    RC_ARRIVED   = 5,   // arrived, stopped
    RC_NO_SIGNAL = 6,   // no BLE RSSI, waiting
    RC_GIVE_UP   = 7,   // timed out
} recall_state_t;

// Inputs for one control period
typedef struct {
    bool     rssi_ok;        // RSSI available (BLE connected)
    float    rssi_raw;       // latest raw RSSI (averaged in MEASURE: no filter lag)
    float    rssi_dbm;       // Kalman-filtered RSSI (display / distance estimate)
    float    phone_m;        // estimated distance to the phone
    bool     front_ok;       // front range valid
    uint16_t front_mm;       // fused front range (nearer of ultrasonic and ToF)
    bool     right_blocked;  // right side blocked (debounced, with hysteresis)
} recall_input_t;

typedef struct {
    recall_state_t state;
    uint32_t t_start;        // when recall started
    uint32_t t_state;        // when the current state was entered
    float    sum;            // MEASURE accumulator
    uint32_t n;
    uint8_t  phase;          // direction-finding step, see recall.c
    float    m_prev;         // averaged RSSI at the previous measuring point
    float    g_first;        // dB per metre along the leg before the 90 deg probe turn
    int8_t   probe_dir;      // direction of that probe turn (+1 left / -1 right)
    float    last_diff;      // change over the last leg (debug)
    float    last_heading;   // last computed turn angle in rad (debug)
    float    turn_w;         // current turn rate (positive = left)
    uint32_t turn_ms;        // current turn duration
    bool     bypass_next;    // after the turn: BYPASS (true) or DRIVE (false)
    uint8_t  near_n;         // consecutive near front readings
    uint16_t legs, turns, avoids;   // statistics
} recall_t;

void recall_init(recall_t *r);
void recall_start(recall_t *r, uint32_t now_ms);
void recall_stop(recall_t *r);
bool recall_active(const recall_t *r);
const char *recall_state_name(recall_state_t s);

// Call every control period (20 ms). Writes the desired linear speed v (m/s) and angular
// speed w (rad/s, left positive). Outputs zero when recall is not active.
void recall_step(recall_t *r, uint32_t now_ms, const recall_input_t *in, float *v, float *w);
