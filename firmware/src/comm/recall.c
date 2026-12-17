// recall.c - see recall.h for the strategy; tests and simulation in tests/test_recall.c
#include "recall.h"
#include <string.h>
#include <math.h>

// Direction-finding steps
enum { PH_START = 0, PH_ALONG, PH_PERP };
//   PH_START: just started / just went around an obstacle: this measurement is only a baseline
//   PH_ALONG: just drove a leg along some heading: gives the change along that heading
//   PH_PERP : just drove a leg after a 90 deg turn: gives the perpendicular change -> gradient

#define HALF_PI 1.5707963f
#define PI_F    3.1415927f
#define LEG_M   (RECALL_SPEED_MPS * RECALL_LEG_MS / 1000.0f)   // length of one leg (m)

static void enter(recall_t *r, recall_state_t s, uint32_t now) {
    r->state = s;
    r->t_state = now;
}

void recall_init(recall_t *r) {
    memset(r, 0, sizeof(*r));
    r->state = RC_OFF;
}

void recall_start(recall_t *r, uint32_t now) {
    memset(r, 0, sizeof(*r));
    r->t_start = now;
    enter(r, RC_MEASURE, now);           // measure first: that is the baseline
}

void recall_stop(recall_t *r) {
    r->state = RC_OFF;
}

bool recall_active(const recall_t *r) {
    return r->state != RC_OFF;
}

const char *recall_state_name(recall_state_t s) {
    static const char *N[] = {"OFF", "MEASURE", "DRIVE", "TURN", "BYPASS", "ARRIVED", "NO_SIGNAL", "GIVE_UP"};
    return (unsigned)s < sizeof(N) / sizeof(N[0]) ? N[s] : "?";
}

// Turn in place by angle (rad); dir > 0 left (counter-clockwise), dir < 0 right
static void start_turn(recall_t *r, uint32_t now, float angle, int dir, bool bypass_after) {
    r->turn_w      = dir > 0 ? RECALL_TURN_W : -RECALL_TURN_W;
    r->turn_ms     = (uint32_t)(angle / RECALL_TURN_W * 1000.0f * RECALL_TURN_SCALE);
    r->bypass_next = bypass_after;
    r->turns++;
    enter(r, RC_TURN, now);
}

static void start_leg(recall_t *r, uint32_t now, bool bypass) {
    r->legs++;
    r->near_n = 0;
    enter(r, bypass ? RC_BYPASS : RC_DRIVE, now);
}

void recall_step(recall_t *r, uint32_t now, const recall_input_t *in, float *v, float *w) {
    *v = 0.0f;
    *w = 0.0f;
    if (r->state == RC_OFF || r->state == RC_ARRIVED || r->state == RC_GIVE_UP) return;

    // ---- global checks: timeout, no signal, arrival ----
    if (now - r->t_start > RECALL_MAX_MS) { enter(r, RC_GIVE_UP, now); return; }

    if (!in->rssi_ok) {
        if (r->state != RC_NO_SIGNAL) enter(r, RC_NO_SIGNAL, now);
        return;
    }
    if (r->state == RC_NO_SIGNAL) {               // signal is back: start measuring again
        r->sum = 0; r->n = 0;
        r->phase = PH_START;
        enter(r, RC_MEASURE, now);
        return;
    }

    // Front blocked? Require N consecutive near readings so one bad reading does not count.
    if (in->front_ok && in->front_mm < RECALL_FRONT_MM) { if (r->near_n < 255) r->near_n++; }
    else r->near_n = 0;
    bool front_blocked = r->near_n >= RECALL_FRONT_N;

    if (in->phone_m < RECALL_ARRIVE_M || (front_blocked && in->phone_m < RECALL_NEAR_M)) {
        enter(r, RC_ARRIVED, now);
        return;
    }

    uint32_t dt = now - r->t_state;
    switch (r->state) {
    case RC_MEASURE: {
        if (dt < RECALL_SETTLE_MS) return;                             // let the car come to rest
        if (dt < RECALL_SETTLE_MS + RECALL_SAMPLE_MS) {                // sample raw RSSI
            r->sum += in->rssi_raw;
            r->n++;
            return;
        }
        float avg = r->n ? r->sum / (float)r->n : in->rssi_raw;
        r->sum = 0; r->n = 0;

        if (r->phase == PH_START) {                    // baseline: remember it, drive one leg
            r->m_prev = avg;
            r->phase  = PH_ALONG;
            start_leg(r, now, false);
            return;
        }
        float diff = avg - r->m_prev;                  // change over the leg just driven
        r->m_prev    = avg;
        r->last_diff = diff;

        if (diff >= RECALL_GOOD_DB) {                  // clearly stronger: keep the heading
            r->phase = PH_ALONG;
            start_leg(r, now, false);
            return;
        }
        if (r->phase == PH_ALONG) {                    // not good enough: probe the perpendicular
            r->g_first   = diff / LEG_M;
            r->probe_dir = in->right_blocked ? +1 : -1;   // right first; left if right is blocked
            r->phase     = PH_PERP;
            start_turn(r, now, HALF_PI, r->probe_dir, false);
            return;
        }
        // PH_PERP: both components known, compute the gradient direction.
        //   Frame: current heading = forward, left = positive. The previous leg's heading is
        //   now on the right (-90 deg) after a left probe turn, on the left (+90) after a right one.
        float g_fwd = diff / LEG_M;
        float g_lat = (r->probe_dir > 0) ? -r->g_first : r->g_first;
        float ang   = atan2f(g_lat, g_fwd);            // turn angle, left positive, -pi..pi
        r->last_heading = ang;
        r->phase = PH_ALONG;
        if (fabsf(ang) < RECALL_MIN_TURN) start_leg(r, now, false);
        else start_turn(r, now, fabsf(ang), ang > 0 ? +1 : -1, false);
        return;
    }

    case RC_TURN:
        if (dt < r->turn_ms) { *w = r->turn_w; return; }
        start_leg(r, now, r->bypass_next);
        return;

    case RC_DRIVE:
    case RC_BYPASS: {
        if (front_blocked) {                            // blocked ahead: right if clear, else left
            r->avoids++;
            r->phase = PH_START;                        // position is off after the detour: start over
            start_turn(r, now, HALF_PI, in->right_blocked ? +1 : -1, true);
            return;
        }
        uint32_t len = (r->state == RC_DRIVE) ? RECALL_LEG_MS : RECALL_BYPASS_MS;
        if (dt < len) { *v = RECALL_SPEED_MPS; return; }   // right side blocked: keep going (follow it)
        enter(r, RC_MEASURE, now);
        return;
    }

    default:
        return;
    }
}
