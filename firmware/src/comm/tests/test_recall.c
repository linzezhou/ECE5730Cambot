// test_recall.c - recall logic on a PC (no hardware)
//   (build and run with tests/run_tests.py)
//
// 1) deterministic checks: state transitions, avoidance direction, arrival, no signal, timeout
// 2) simulation: an ideal car on a plane, the phone at the origin, RSSI from the path-loss model
//    plus Gaussian noise, through the real Kalman filter, into recall. Success rate and time over random starts.
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "recall.h"
#include "rssi_filter.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s (line %d)\n", msg, __LINE__); fails++; } else printf("ok:   %s\n", msg); } while (0)

static recall_input_t far_clear(float rssi) {
    recall_input_t in = { .rssi_ok = true, .rssi_raw = rssi, .rssi_dbm = rssi, .phone_m = 5.0f,
                          .front_ok = false, .front_mm = 0xFFFF, .right_blocked = false };
    return in;
}

// Step until t_end (20 ms steps); leaves the last v/w in *v, *w
static void run(recall_t *r, uint32_t *t, uint32_t t_end, const recall_input_t *in, float *v, float *w) {
    for (; *t < t_end; *t += 20) recall_step(r, *t, in, v, w);
}

static void unit_tests(void) {
    recall_t r; float v, w; uint32_t t = 1000;
    recall_init(&r);
    CHECK(!recall_active(&r), "init: not active");
    recall_step(&r, t, &(recall_input_t){0}, &v, &w);
    CHECK(v == 0 && w == 0, "off: outputs zero");

    // start: measure (stopped), then drive
    recall_start(&r, t);
    recall_input_t in = far_clear(-70);
    run(&r, &t, t + 500, &in, &v, &w);
    CHECK(r.state == RC_MEASURE && v == 0 && w == 0, "start: measure, stopped");
    run(&r, &t, t + RECALL_SETTLE_MS + RECALL_SAMPLE_MS, &in, &v, &w);
    run(&r, &t, t + 100, &in, &v, &w);
    CHECK(r.state == RC_DRIVE && v > 0 && w == 0, "after first measure: drive forward");

    // leg done, measure: stronger -> keep straight
    run(&r, &t, t + RECALL_LEG_MS + 40, &in, &v, &w);
    CHECK(r.state == RC_MEASURE, "leg done: measure");
    in = far_clear(-67);
    run(&r, &t, t + RECALL_SETTLE_MS + RECALL_SAMPLE_MS + 100, &in, &v, &w);
    CHECK(r.state == RC_DRIVE, "better by 3 dB: keep straight");

    // weaker -> turn 90 deg (right) to probe the perpendicular
    run(&r, &t, t + RECALL_LEG_MS + 40, &in, &v, &w);
    in = far_clear(-70);
    run(&r, &t, t + RECALL_SETTLE_MS + RECALL_SAMPLE_MS + 60, &in, &v, &w);
    CHECK(r.state == RC_TURN && w < 0, "worse: turn right 90 to probe sideways");
    CHECK(r.turn_ms > 1200 && r.turn_ms < 1400, "90 deg turn time ~1.3 s");

    // perpendicular leg shows no change -> gradient points back along the first leg = to the right -> turn right ~90
    run(&r, &t, t + r.turn_ms + 40, &in, &v, &w);
    CHECK(r.state == RC_DRIVE, "turn done: drive the perpendicular leg");
    run(&r, &t, t + RECALL_LEG_MS + 40, &in, &v, &w);
    run(&r, &t, t + RECALL_SETTLE_MS + RECALL_SAMPLE_MS + 60, &in, &v, &w);
    CHECK(r.state == RC_TURN && w < 0 && r.turn_ms > 1000 && r.turn_ms < 1700,
          "gradient behind-right: turn right ~90 (total ~180 from the first leg)");

    // first leg weaker, perpendicular much stronger -> keep straight (no turn)
    recall_start(&r, t); in = far_clear(-70);
    run(&r, &t, t + RECALL_SETTLE_MS + RECALL_SAMPLE_MS + 60, &in, &v, &w);
    run(&r, &t, t + RECALL_LEG_MS + 40, &in, &v, &w);
    in = far_clear(-70.5f);
    run(&r, &t, t + RECALL_SETTLE_MS + RECALL_SAMPLE_MS + 60, &in, &v, &w);
    run(&r, &t, t + r.turn_ms + 40, &in, &v, &w);
    run(&r, &t, t + RECALL_LEG_MS + 40, &in, &v, &w);
    in = far_clear(-66);
    run(&r, &t, t + RECALL_SETTLE_MS + RECALL_SAMPLE_MS + 60, &in, &v, &w);
    CHECK(r.state == RC_DRIVE, "perpendicular much better: keep straight");

    // not better and right blocked -> probe by turning left
    recall_start(&r, t); in = far_clear(-70);
    run(&r, &t, t + RECALL_SETTLE_MS + RECALL_SAMPLE_MS + 60, &in, &v, &w);
    run(&r, &t, t + RECALL_LEG_MS + 40, &in, &v, &w);
    in.right_blocked = true;
    run(&r, &t, t + RECALL_SETTLE_MS + RECALL_SAMPLE_MS + 60, &in, &v, &w);
    CHECK(r.state == RC_TURN && w > 0, "not better + right blocked: probe by turning left");

    // blocked ahead while driving, right clear -> turn right, then BYPASS
    recall_start(&r, t); in = far_clear(-70);
    run(&r, &t, t + RECALL_SETTLE_MS + RECALL_SAMPLE_MS + 60, &in, &v, &w);
    CHECK(r.state == RC_DRIVE, "drive before obstacle");
    in.front_ok = true; in.front_mm = 250;
    run(&r, &t, t + 20 * (RECALL_FRONT_N - 1), &in, &v, &w);
    CHECK(r.state == RC_DRIVE, "obstacle: not yet (debounce)");
    run(&r, &t, t + 40, &in, &v, &w);
    CHECK(r.state == RC_TURN && w < 0 && r.bypass_next, "front blocked, right clear: turn right then bypass");
    in.front_ok = false;
    run(&r, &t, t + r.turn_ms + 40, &in, &v, &w);
    CHECK(r.state == RC_BYPASS && v > 0, "after avoid turn: bypass forward");

    // blocked ahead and on the right -> turn left
    in.front_ok = true; in.front_mm = 250; in.right_blocked = true;
    run(&r, &t, t + 20 * (RECALL_FRONT_N + 1), &in, &v, &w);
    CHECK(r.state == RC_TURN && w > 0, "front + right blocked: turn left");

    // right blocked, front clear -> keep going
    recall_start(&r, t); in = far_clear(-70); in.right_blocked = true;
    run(&r, &t, t + RECALL_SETTLE_MS + RECALL_SAMPLE_MS + 60, &in, &v, &w);
    run(&r, &t, t + 500, &in, &v, &w);
    CHECK(r.state == RC_DRIVE && v > 0, "right blocked, front clear: keep going forward");

    // arrival
    in.phone_m = 0.5f;
    run(&r, &t, t + 40, &in, &v, &w);
    CHECK(r.state == RC_ARRIVED && v == 0 && w == 0, "phone < 0.6 m: arrived, stopped");
    in.phone_m = 5.0f;
    run(&r, &t, t + 1000, &in, &v, &w);
    CHECK(r.state == RC_ARRIVED && v == 0, "arrived stays arrived");

    // blocked ahead and phone within 1.2 m -> arrived (the obstacle is the person)
    recall_start(&r, t); in = far_clear(-60); in.phone_m = 1.0f; in.front_ok = true; in.front_mm = 250;
    run(&r, &t, t + 200, &in, &v, &w);
    CHECK(r.state == RC_ARRIVED, "blocked and near: arrived");

    // no signal -> wait; signal back -> measure again
    recall_start(&r, t); in = far_clear(-70); in.rssi_ok = false;
    run(&r, &t, t + 200, &in, &v, &w);
    CHECK(r.state == RC_NO_SIGNAL && v == 0 && w == 0, "no RSSI: wait");
    in.rssi_ok = true;
    run(&r, &t, t + 40, &in, &v, &w);
    CHECK(r.state == RC_MEASURE, "RSSI back: measure again");

    // timeout -> give up
    recall_start(&r, t); in = far_clear(-70);
    run(&r, &t, t + RECALL_MAX_MS + 100, &in, &v, &w);
    CHECK(r.state == RC_GIVE_UP && v == 0 && w == 0, "timeout: give up");

    recall_stop(&r);
    CHECK(!recall_active(&r), "stop: inactive");
}

// ---------------- simulation ----------------
static double gauss(void) {
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

// Returns time to arrive in seconds, -1 if not arrived, -2 if it stopped far from the phone
static double simulate(double x, double y, double th, double noise_db, double turn_err, int verbose) {
    const double A = RSSI_DEFAULT_A, n = RSSI_DEFAULT_N;   // same model parameters as the firmware
    recall_t r; rssi_kf_t kf;
    rssi_kf_init(&kf, RSSI_DEFAULT_Q, RSSI_DEFAULT_R);
    float filt = 0, rawf = 0;
    uint32_t t = 0;
    recall_start(&r, t);
    recall_state_t prev = RC_OFF;
    for (; t < RECALL_MAX_MS + 1000; t += 20) {
        double d = hypot(x, y);                              // the phone is at the origin
        if (t % 100 == 0) {                                  // RSSI read at 10 Hz
            double raw = A - 10 * n * log10(d < 0.1 ? 0.1 : d) + noise_db * gauss();
            rawf = (float)lround(raw);
            filt = rssi_kf_update(&kf, rawf);
        }
        recall_input_t in = { .rssi_ok = true, .rssi_raw = rawf, .rssi_dbm = filt,
                              .phone_m = rssi_to_distance(filt, RSSI_DEFAULT_A, RSSI_DEFAULT_N),
                              .front_ok = false, .front_mm = 0xFFFF, .right_blocked = false };
        float v, w;
        recall_step(&r, t, &in, &v, &w);
        if (verbose && r.state != prev) {
            printf("  t=%5.1fs  %-8s  pos=(%5.2f,%5.2f) d=%.2fm filt=%.1f est=%.2fm diff=%+.1f turn=%+.0fdeg\n",
                   t / 1000.0, recall_state_name(r.state), x, y, d, filt, in.phone_m, r.last_diff,
                   r.last_heading * 57.3);
            prev = r.state;
        }
        th += w * (1.0 + turn_err) * 0.02;                  // real turns are off by turn_err
        x  += v * 0.02 * cos(th);
        y  += v * 0.02 * sin(th);
        if (r.state == RC_ARRIVED) return hypot(x, y) < 1.5 ? t / 1000.0 : -2;   // must really be near the phone
        if (r.state == RC_GIVE_UP) return -1;
    }
    return -1;
}

int main(void) {
    unit_tests();

    printf("\n--- one verbose run: start 4 m away, facing away from the phone, noise 4 dB ---\n");
    srand(1);
    double tv = simulate(4.0, 0.0, 0.0, 4.0, 0.1, 1);
    printf("  result: %s %.1f s\n", tv > 0 ? "arrived in" : "FAILED", tv);

    for (int ni = 0; ni < 3; ni++) {
        double noise = (double[]){2.0, 4.0, 6.0}[ni];
        int ok = 0, falsearr = 0, N = 200; double sum = 0;
        srand(42);
        for (int i = 0; i < N; i++) {
            double ang = 2 * M_PI * rand() / RAND_MAX, dist = 2.0 + 3.0 * rand() / RAND_MAX;
            double th  = 2 * M_PI * rand() / RAND_MAX;
            double terr = 0.4 * rand() / RAND_MAX - 0.2;   // +/-20 % turn error per run
            double res = simulate(dist * cos(ang), dist * sin(ang), th, noise, terr, 0);
            if (res > 0) { ok++; sum += res; } else if (res == -2) falsearr++;
        }
        printf("noise %.0f dB: arrived %d/%d (%.0f%%), avg %.0f s, false 'arrived' far away %d\n",
               noise, ok, N, 100.0 * ok / N, ok ? sum / ok : 0, falsearr);
    }

    printf("\n%s (%d failures)\n", fails ? "UNIT TESTS FAILED" : "all unit tests passed", fails);
    return fails ? 1 : 0;
}
