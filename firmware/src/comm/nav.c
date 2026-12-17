// nav.c - recall with odometry, EKF phone estimate and Bug-style avoidance (see nav.h)
//
// Continuous mode: the car never stops to measure. RSSI readings that arrive while it
// moves are averaged over short windows (NAV_WIN_MS); each window average goes into the
// EKF together with the pose at that moment.
//   1. probe: NAV_PROBE_LEGS short legs with 90 deg left turns, so the first
//      measurements come from different directions
//   2. steer: drive toward the EKF estimate, correcting the heading on the move;
//      only a large heading error (> NAV_BIG_TURN) turns in place first
//   3. arrive: NAV_ARRIVE_WINS windows in a row say the phone is within NAV_ARRIVE_M
// MEASURE is now an instant "plan the next leg" step, not a stop.
#include "nav.h"
#include "ekf.h"
#include <string.h>
#include <math.h>

#define NAV_TURN_W_MIN   0.4f    // slowest turn rate: below this the wheels may not move
#define NAV_TURN_KP      2.0f    // turn rate per rad of heading error
#define NAV_TURN_MAX_MS  6000    // a turn that takes longer is abandoned (wheel blocked?)
#define NAV_HOLD_W_MAX   0.5f    // FOLLOW: max steering while tracking the obstacle
#define NAV_WALL_MM      200     // FOLLOW: keep the obstacle this far on the right
#define NAV_WALL_KP      2.0f    // rad/s per metre of wall-distance error
#define NAV_PASS_M       0.20f   // FOLLOW: drive this far after the right side clears
#define NAV_PROBE_LEGS   3       // probe legs before steering to the estimate
#define NAV_WIN_MS       500     // average RSSI over this window, then feed the EKF
#define NAV_STEER_KP     1.5f    // steering toward the target heading while driving
#define NAV_STEER_W_MAX  0.8f
#define NAV_BIG_TURN     1.0f    // heading error above ~57 deg: turn in place first
#define NAV_ARRIVE_WINS  2       // "close" windows in a row before arriving
#define NAV_EKF_R        16.0f   // EKF noise of one window average (dB^2): fewer samples than a stop
#define NAV_BAD_WINS     3       // windows in a row where estimate and signal disagree -> re-probe
#define NAV_CHECK_M      1.5f    // steering: every this many metres, check the signal got stronger
#define NAV_WORSE_M      0.3f    // signal distance grew by more than this -> estimate is wrong

static ekf_t ekf;                // phone position estimate, owned by nav
static bool  pass_on;            // FOLLOW: right side has cleared, driving past the corner
static float pass_x, pass_y;     // where it cleared
static uint32_t win_t0;          // start of the current RSSI window
static uint32_t prev_t;          // [fix] timestamp of the last RSSI sample used
static float    win_x, win_y;    // [fix] sum of the poses where this window's samples were taken
static uint8_t  close_n;         // consecutive "close" windows
static float    driven_m;        // path length since start (pose uncertainty for the EKF)
static float    last_x, last_y;
static float    follow_d0;       // [fix] driven_m when following this obstacle began
static uint8_t  bad_n;           // consecutive windows where the estimate looks wrong
static float    sig_s;           // smoothed signal distance (m), 0 = none yet
static float    leg_sig0;        // sig_s when the current steering leg started

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void enter(nav_t *n, nav_state_t s, uint32_t now)
{
    n -> state = s;
    n -> t_state = now;
}

void nav_init(nav_t *n)
{
    memset(n, 0, sizeof(*n));
    n -> state = NAV_OFF;
    ekf_init(&ekf, EKF_A_DEFAULT, EKF_N_DEFAULT, NAV_EKF_R);
}

void nav_start(nav_t *n, uint32_t now)
{
    memset(n, 0, sizeof(*n));
    n -> t_start = now;
    ekf_reset(&ekf);                 // new recall: forget the old phone estimate
    win_t0 = now; prev_t = 0; win_x = win_y = 0.0f; close_n = 0; bad_n = 0; sig_s = 0.0f;
    driven_m = 0.0f; last_x = last_y = NAN;
    enter(n, NAV_MEASURE, now);      // plan the first leg (no stop)
}

void nav_stop(nav_t *n){
    n -> state = NAV_OFF;
}

bool nav_active(const nav_t *n)
{
    return n->state != NAV_OFF;
}

const char *nav_state_name(nav_state_t s)
{
    static const char *N[] = {"OFF", "MEASURE", "TURN", "DRIVE", "FOLLOW",
                              "ESCAPE", "PAUSED", "ARRIVED", "NO_SIGNAL", "GIVE_UP"};
    return (unsigned)s < sizeof(N) / sizeof(N[0]) ? N[s] : "?";
}

// Read-only view of the phone estimate, for printing / the web page.
const ekf_t *nav_ekf(void) { return &ekf; }

// ---------------- helpers ----------------

// Restart the stuck-detection window at the current pose.
static void reset_chk(nav_t *n, const odom_pose_t *p, uint32_t now)
{
    n->chk_x = p->x;
    n->chk_y = p->y;
    n->t_chk = now;
}

// Turn in place to heading th, then enter state 'after'.
static void start_turn(nav_t *n, uint32_t now, float th, nav_state_t after)
{
    n->target_th  = odom_angle_diff(th, 0.0f);
    n->after_turn = after;
    n->turns++;
    enter(n, NAV_TURN, now);
}

// Plan the next leg (instant, the car does not stop).
static void start_measure(nav_t *n, uint32_t now)
{
    enter(n, NAV_MEASURE, now);
}

// Still probing? (few legs so far and the estimate is not trusted yet)
static bool probing(const nav_t *n)
{
    return n->legs < NAV_PROBE_LEGS && ekf_sigma(&ekf) >= NAV_TRUST_M;
}

// Front blocked for NAV_FRONT_N periods in a row?
static bool front_blocked(nav_t *n, const nav_input_t *in)
{
    // [fix] count only new measurements: one ultrasonic result is read ~6 times
    if (in->front_ok && in->front_mm < NAV_FRONT_MM) { if (in->front_new && n->near_n < 255) n->near_n++; }
    else n->near_n = 0;
    return n->near_n >= NAV_FRONT_N;
}

// Blocked ahead: arrived if the phone is close (the obstacle is probably the person),
// otherwise turn left 90 deg so the obstacle ends up on the right, and follow it.
static void on_blocked(nav_t *n, uint32_t now, const nav_input_t *in)
{
    n->near_n = 0;
    // smoothed signal AND the estimate must both say "near": one noisy window is not enough
    // [fix] ...and the estimate must be trusted, or a wall near a noisy reading would count
    if (sig_s > 0.0f && sig_s < NAV_NEAR_M && ekf_range(&ekf, in->pose.x, in->pose.y) < NAV_NEAR_M + 0.5f
        && ekf_sigma(&ekf) < NAV_TRUST_M) {
        enter(n, NAV_ARRIVED, now);
        return;
    }
    n->avoids++;
    if (n->state != NAV_FOLLOW) follow_d0 = driven_m;   // [fix] a new obstacle: restart the path budget
    start_turn(n, now, in->pose.th + PI / 2, NAV_FOLLOW);
}

// Collect RSSI while moving; every NAV_WIN_MS feed the window average to the EKF.
// Returns true when the phone is reached.
static bool sample_rssi(nav_t *n, uint32_t now, const nav_input_t *in)
{
    const odom_pose_t *p = &in->pose;

    if (!isnan(last_x)) driven_m += hypotf(p->x - last_x, p->y - last_y);
    last_x = p->x; last_y = p->y;

    if (in->rssi_t_ms != prev_t) {             // [fix] a new reading: its timestamp changed
        n->sum += in->rssi_raw;
        n->n++;
        win_x += p->x;                         // [fix] remember where it was measured
        win_y += p->y;
        prev_t = in->rssi_t_ms;
    }

    if (now - win_t0 < NAV_WIN_MS) return false;
    win_t0 = now;
    if (n->n == 0) return false;

    float avg = n->sum / n->n;
    float mx = win_x / n->n, my = win_y / n->n;   // [fix] average position of the samples,
    n->sum = 0.0f; n->n = 0;                      // not where the car is at the window's end
    win_x = win_y = 0.0f;
    n->last_meas = avg;
    ekf_update(&ekf, avg, mx, my, p->th, driven_m);

    float sig_m = ekf_rssi_to_m(&ekf, avg);           // distance the signal says
    float est_m = ekf_range(&ekf, p->x, p->y);        // distance the estimate says
    sig_s = sig_s == 0.0f ? sig_m : 0.7f * sig_s + 0.3f * sig_m;

    // Sanity: the estimate is far beyond what the signal allows -> it ran away, probe again
    bad_n = est_m > 2.0f * sig_m + 1.0f ? bad_n + 1 : 0;
    if (bad_n >= NAV_BAD_WINS) {
        ekf_reset(&ekf);
        bad_n = 0;
        n->legs = 0;
        if (n->state == NAV_DRIVE) start_measure(n, now);
    }

    // Arrived: the signal says close AND the estimate agrees (one noisy window is not enough)
    close_n = (sig_m < NAV_ARRIVE_M && est_m < 2.0f * NAV_ARRIVE_M) ? close_n + 1 : 0;
    return close_n >= NAV_ARRIVE_WINS;
}

// ---------------- main step ----------------

void nav_step(nav_t *n, uint32_t now, const nav_input_t *in, float *v, float *w)
{
    *v = 0.0f;
    *w = 0.0f;
    const odom_pose_t *p = &in->pose;

    // ---- states that do nothing ----
    if (n->state == NAV_OFF || n->state == NAV_ARRIVED || n->state == NAV_GIVE_UP) return;

    // ---- global check 1: timeout ----
    if (now - n->t_start > NAV_MAX_MS) { enter(n, NAV_GIVE_UP, now); return; }

    // ---- global check 2: safety is backing up / holding -> pause ----
    if (in->safety_busy) {
        if (n->state != NAV_PAUSED) { n->resume = n->state; enter(n, NAV_PAUSED, now); }
        return;
    }

    // ---- global check 3: no RSSI, or too old ----
    bool rssi_fresh = in->rssi_ok && in->rssi_age_ms <= NAV_RSSI_STALE_MS;
    if (!rssi_fresh) {
        if (n->state != NAV_NO_SIGNAL) enter(n, NAV_NO_SIGNAL, now);
        return;
    }

    // ---- measure on the move ----
    if (sample_rssi(n, now, in)) { enter(n, NAV_ARRIVED, now); return; }

    switch (n->state) {
    case NAV_PAUSED:
        // safety is done: carry on where we were
        n->near_n = 0;
        reset_chk(n, p, now);
        enter(n, n->resume, now);
        break;

    case NAV_NO_SIGNAL:
        // signal is back: plan again
        start_measure(n, now);
        break;

    case NAV_MEASURE: {
        // plan the next leg: first leg straight on, then probe 90 deg left, then the estimate
        float th;
        if (n->legs == 0)        th = p->th;
        else if (probing(n))     th = p->th + PI / 2;
        else                     th = ekf_bearing(&ekf, p->x, p->y);
        n->legs++;
        leg_sig0 = sig_s;
        n->leg_x0 = p->x;
        n->leg_y0 = p->y;
        n->near_n = 0;
        reset_chk(n, p, now);
        if (fabsf(odom_angle_diff(th, p->th)) > NAV_HEADING_TOL) start_turn(n, now, th, NAV_DRIVE);
        else { n->target_th = odom_angle_diff(th, 0.0f); enter(n, NAV_DRIVE, now); }
        break;
    }

    case NAV_TURN: {
        float err = odom_angle_diff(n->target_th, p->th);
        if (now - n->t_state > NAV_TURN_MAX_MS) {
            // [fix] the turn never got there (wheel blocked?): that is a failure, not "done".
            // Count it as stuck and back off, instead of driving off in the wrong direction.
            n->stucks++;
            enter(n, NAV_ESCAPE, now);
            break;
        }
        if (fabsf(err) < NAV_HEADING_TOL) {
            // done: start the next leg from here
            n->leg_x0 = p->x;
            n->leg_y0 = p->y;
            n->near_n = 0;
            pass_on = false;
            reset_chk(n, p, now);
            enter(n, n->after_turn, now);
            break;
        }
        float mag = clampf(NAV_TURN_KP * fabsf(err), NAV_TURN_W_MIN, NAV_TURN_W);   // slow down near the target
        *w = err > 0 ? mag : -mag;
        break;
    }

    case NAV_DRIVE:
        if (front_blocked(n, in)) { on_blocked(n, now, in); break; }

        if (n->legs <= NAV_PROBE_LEGS && probing(n)) {
            // probe leg: straight, fixed length
            if (hypotf(p->x - n->leg_x0, p->y - n->leg_y0) >= NAV_LEG_M) { start_measure(n, now); break; }
        } else {
            // steer toward the estimate, re-aimed every period
            if (ekf_range(&ekf, p->x, p->y) < NAV_ARRIVE_M && close_n == 0) {
                // reached the estimate but the signal says no: the estimate was wrong, probe again
                ekf_reset(&ekf);
                n->legs = 0;
                start_measure(n, now);
                break;
            }
            if (hypotf(p->x - n->leg_x0, p->y - n->leg_y0) >= NAV_CHECK_M) {
                // progress check: driving toward the estimate must bring the phone closer
                if (sig_s > leg_sig0 + NAV_WORSE_M) { ekf_reset(&ekf); n->legs = 0; }
                start_measure(n, now);
                break;
            }
            n->target_th = ekf_bearing(&ekf, p->x, p->y);
            if (fabsf(odom_angle_diff(n->target_th, p->th)) > NAV_BIG_TURN) {
                start_turn(n, now, n->target_th, NAV_DRIVE);
                break;
            }
        }
        *v = NAV_SPEED_MPS;
        *w = clampf(NAV_STEER_KP * odom_angle_diff(n->target_th, p->th), -NAV_STEER_W_MAX, NAV_STEER_W_MAX);
        break;

    case NAV_FOLLOW: {
        if (front_blocked(n, in)) { on_blocked(n, now, in); break; }   // inner corner: left again
        // [fix] budget on the path actually driven: circling a small obstacle never gets far
        // from where it started, so the straight-line distance would never run out
        if (driven_m - follow_d0 >= NAV_FOLLOW_MAX_M) { start_measure(n, now); break; }

        bool right_clear = !in->right_ok || in->right_mm > NAV_SIDE_CLEAR_MM;
        if (right_clear && !pass_on) { pass_on = true; pass_x = p->x; pass_y = p->y; }
        if (!right_clear) pass_on = false;
        if (pass_on && hypotf(p->x - pass_x, p->y - pass_y) >= NAV_PASS_M) {
            start_measure(n, now);                 // past the obstacle: head for the phone again
            break;
        }

        *v = NAV_SPEED_MPS;
        if (!right_clear) {                        // keep the obstacle NAV_WALL_MM away on the right
            float e = ((float)in->right_mm - NAV_WALL_MM) / 1000.0f;   // + : too far -> turn right
            *w = clampf(-NAV_WALL_KP * e, -NAV_HOLD_W_MAX, NAV_HOLD_W_MAX);
        }
        break;
    }

    case NAV_ESCAPE:
        if (now - n->t_state < NAV_ESCAPE_MS) { *v = -NAV_SPEED_MPS; break; }
        start_turn(n, now, p->th + PI / 2, NAV_MEASURE);   // backed up: turn left, plan again
        break;

    default:
        n->state = NAV_OFF;
        return;
    }

    if ((n->state == NAV_DRIVE || n->state == NAV_FOLLOW) && *v > 0.0f) {
        if (now - n->t_chk >= NAV_STUCK_MS) {
            if (hypotf(p->x - n->chk_x, p->y - n->chk_y) < NAV_STUCK_M) {
                n->stucks++;
                *v = 0.0f; *w = 0.0f;
                enter(n, NAV_ESCAPE, now);
            }
            reset_chk(n, p, now);
        }
    }
}
