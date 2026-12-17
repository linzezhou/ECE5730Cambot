// test_rssi_filter.c - Kalman filter and distance model (runs on a PC; see tests/run_tests.py)
#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include "rssi_filter.h"

static int fails, total;
#define CHECK(c) do { total++; if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define NEAR(a, b, tol) (fabsf((a) - (b)) <= (tol))

// Deterministic "Gaussian" noise (same result on every machine): sum of 12 uniforms - 6 ~ N(0,1)
static uint32_t rng = 12345;
static float urand(void) { rng = rng * 1664525u + 1013904223u; return (rng >> 8) / 16777216.0f; }
static float gauss(void) { float s = 0; for (int i = 0; i < 12; i++) s += urand(); return s - 6.0f; }

int main(void) {
    rssi_kf_t kf;

    // ---------- 1. the first measurement becomes the estimate ----------
    rssi_kf_init(&kf, RSSI_DEFAULT_Q, RSSI_DEFAULT_R);
    CHECK(NEAR(rssi_kf_update(&kf, -63.0f), -63.0f, 1e-4f));
    CHECK(kf.init);

    // ---------- 2. smoothing: true value -60, noise sigma 4 dB ----------
    rssi_kf_init(&kf, RSSI_DEFAULT_Q, RSSI_DEFAULT_R);
    double sum_in = 0, sq_in = 0, sum_out = 0, sq_out = 0; int n = 0;
    for (int i = 0; i < 400; i++) {
        float z = -60.0f + 4.0f * gauss();
        float x = rssi_kf_update(&kf, z);
        if (i >= 30) {                      // skip the initial convergence
            sum_in += z; sq_in += z * z; sum_out += x; sq_out += x * x; n++;
        }
    }
    double var_in  = sq_in / n  - (sum_in / n) * (sum_in / n);
    double var_out = sq_out / n - (sum_out / n) * (sum_out / n);
    printf("smoothing: input var %.2f dB^2 -> output var %.2f dB^2, mean %.2f dBm\n",
           var_in, var_out, sum_out / n);
    CHECK(var_out < 0.25 * var_in);         // variance down to at most 1/4
    CHECK(fabs(sum_out / n - (-60.0)) < 1.0);   // no bias

    // ---------- 3. tracking: step from -60 to -70 (no noise), must follow within 30 steps ----------
    rssi_kf_init(&kf, RSSI_DEFAULT_Q, RSSI_DEFAULT_R);
    for (int i = 0; i < 50; i++) rssi_kf_update(&kf, -60.0f);
    float x = 0;
    for (int i = 0; i < 30; i++) x = rssi_kf_update(&kf, -70.0f);
    printf("step -60 -> -70: after 30 steps x = %.2f\n", x);
    CHECK(NEAR(x, -70.0f, 1.0f));

    // ---------- 4. outlier: one -90 after settling barely moves the estimate ----------
    rssi_kf_init(&kf, RSSI_DEFAULT_Q, RSSI_DEFAULT_R);
    for (int i = 0; i < 50; i++) rssi_kf_update(&kf, -60.0f);
    float before = kf.x;
    float after  = rssi_kf_update(&kf, -90.0f);
    CHECK(NEAR(after, before, 1.0f));
    CHECK(kf.rejected == 1);

    // ---------- 5. a real large change (-60 -> -80) must not be blocked forever ----------
    // (keeping the predicted P on rejection makes P grow, so the gate widens over time)
    rssi_kf_init(&kf, RSSI_DEFAULT_Q, RSSI_DEFAULT_R);
    for (int i = 0; i < 50; i++) rssi_kf_update(&kf, -60.0f);
    for (int i = 0; i < 150; i++) x = rssi_kf_update(&kf, -80.0f);
    printf("step -60 -> -80: after 150 steps x = %.2f (rejected %u)\n", x, kf.rejected);
    CHECK(NEAR(x, -80.0f, 1.0f));

    // ---------- 5b. RSSI_RESET_AFTER rejections in a row -> jump to the new value at once ----------
    rssi_kf_init(&kf, RSSI_DEFAULT_Q, RSSI_DEFAULT_R);
    for (int i = 0; i < 50; i++) rssi_kf_update(&kf, -70.0f);
    unsigned rej0 = kf.rejected;
    for (int i = 0; i < RSSI_RESET_AFTER; i++) x = rssi_kf_update(&kf, -45.0f);   // phone suddenly 25 dB closer
    printf("jump -70 -> -45: after %d readings x = %.2f\n", RSSI_RESET_AFTER, x);
    CHECK(kf.rejected - rej0 == RSSI_RESET_AFTER);
    CHECK(NEAR(x, -45.0f, 0.5f));
    // a single outlier does not trigger the reset
    rssi_kf_init(&kf, RSSI_DEFAULT_Q, RSSI_DEFAULT_R);
    for (int i = 0; i < 50; i++) rssi_kf_update(&kf, -60.0f);
    for (int i = 0; i < 20; i++) x = rssi_kf_update(&kf, (i % 4 == 0) ? -95.0f : -60.0f);
    CHECK(NEAR(x, -60.0f, 1.0f));

    // ---------- 6. distance model ----------
    CHECK(NEAR(rssi_to_distance(-50.0f, -50.0f, 2.0f), 1.0f,  0.01f));
    CHECK(NEAR(rssi_to_distance(-70.0f, -50.0f, 2.0f), 10.0f, 0.05f));
    CHECK(NEAR(rssi_to_distance(-30.0f, -50.0f, 2.0f), 0.1f,  0.005f));
    CHECK(NEAR(rssi_to_distance(-55.0f, -55.0f, 2.5f), 1.0f,  0.01f));
    CHECK(NEAR(rssi_to_distance(-80.0f, -55.0f, 2.5f), 10.0f, 0.05f));

    printf("%d / %d checks passed\n", total - fails, total);
    if (!fails) printf("all rssi filter tests passed\n");
    return fails != 0;
}
