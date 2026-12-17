// rssi_filter.h - scalar Kalman filter for BLE RSSI, and RSSI -> distance
//
// No hardware access; tested on a PC in tests/test_rssi_filter.c.
//
// State x = "true" RSSI (dBm), measurement z = raw RSSI:
//   predict:  P = P + Q
//   gain:     K = P / (P + R)
//   update:   x = x + K * (z - x)
//             P = (1 - K) * P
//
// Q: process noise - how much the true RSSI can change per step (car or person moving).
//    Larger Q follows faster but smooths less.
// R: measurement noise - variance of one raw reading (dB^2). Calibrate by logging ~200
//    readings at a fixed distance and taking the variance.
//
// Outlier gate: an innovation larger than GATE_SIGMA standard deviations is skipped.
// If RESET_AFTER readings in a row are skipped, the true value has really changed
// (e.g. the phone was moved), so the filter restarts from the new reading.
//
// Distance (log-distance path-loss model):
//   RSSI = A - 10 * n * log10(d)   =>   d = 10 ^ ((A - RSSI) / (10 * n))
//   A: RSSI at 1 m; n: path-loss exponent (2 in free space, 2..4 indoors)
#pragma once
#include <stdbool.h>

// Defaults until calibrated with a tape measure
#define RSSI_DEFAULT_Q      0.5f
#define RSSI_DEFAULT_R      36.0f    // ~ +/-6 dB; phone BLE hops channels, so raw RSSI is noisy
#define RSSI_DEFAULT_A      (-50.0f)
#define RSSI_DEFAULT_N      4.6f
#define RSSI_GATE_SIGMA     3.0f
#define RSSI_RESET_AFTER    5

typedef struct {
    float x;             // estimate (dBm)
    float P;             // estimate variance
    float Q, R;
    bool  init;          // first measurement seen
    unsigned rejected;   // total readings skipped by the gate (debug)
    unsigned consec;     // consecutive skips, cleared on accept
} rssi_kf_t;

void  rssi_kf_init(rssi_kf_t *kf, float Q, float R);

// Feed one raw reading, get the filtered estimate.
float rssi_kf_update(rssi_kf_t *kf, float z);

// RSSI -> distance in metres
float rssi_to_distance(float rssi, float A, float n);
