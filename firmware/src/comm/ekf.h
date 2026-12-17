// ekf.h - estimate the phone's position (x, y) from RSSI measured at known robot poses
//
// Pure math, no hardware access, testable on a PC.
// Frame: the odometry frame (x forward at boot, y left, metres).
//
// State     p = (px, py)            phone position, assumed (almost) still
// Measure   z = averaged raw RSSI   taken while the robot is stopped (nav MEASURE),
//                                   NOT the Kalman-filtered RSSI (that one lags)
// Model     h(p) = A - 10 n log10(d),  d = |p - r|,  r = robot position
// Jacobian  H = dh/dp = -10 n / ln(10) * (p - r)^T / d^2
//
// One RSSI reading only says "how far", not "which way". The robot must measure from
// several positions that are not on one line before the estimate means anything;
// ekf_sigma() tells nav how much to trust it.
//
// First measurement: start at the measured range straight ahead, with a large
// uncertainty. Readings whose innovation is beyond EKF_GATE sigma are rejected;
// after EKF_RESET_N rejections in a row the filter restarts (phone moved or bad start).
#pragma once
#include <stdint.h>
#include <stdbool.h>

// ---- tuning (A, n from tonight's calibration; R from the spread of the same data) ----
#define EKF_A_DEFAULT     (-50.0f)  // RSSI at 1 m (dBm)
#define EKF_N_DEFAULT     4.6f      // path-loss exponent
#define EKF_R_DEFAULT     9.0f      // variance of one averaged measurement (dB^2), ~3 dB
#define EKF_Q             0.0025f   // process noise per update (m^2): phone drifts ~5 cm
#define EKF_POSE_SIGMA_K  0.05f     // robot pose error: 5 % of the distance driven since start
#define EKF_GATE          3.0f      // reject innovations beyond 3 sigma
#define EKF_RESET_N       3         // restart after this many rejections in a row
#define EKF_MIN_D         0.20f     // clamp the range in the model (log10 blows up near 0)

typedef struct {
    bool     init;          // false until the first measurement
    float    px, py;        // estimated phone position (m)
    float    P[2][2];       // covariance (m^2)
    float    A, n, R;       // model parameters
    uint8_t  reject_run;    // consecutive rejections
    uint16_t updates;       // accepted measurements (debug)
    uint16_t rejected;      // rejected measurements (debug)
    float    last_innov;    // last innovation z - h (dB, debug)
} ekf_t;

// Set the model parameters and clear the state.
void ekf_init(ekf_t *e, float A, float n, float R);

// Forget the estimate, keep the parameters (call when recall starts).
void ekf_reset(ekf_t *e);

// One measurement: averaged RSSI z (dBm) taken at robot pose (rx, ry, rth).
// driven_m = distance driven since recall started (pose uncertainty grows with it).
// Returns true if accepted, false if gated out.
bool ekf_update(ekf_t *e, float z, float rx, float ry, float rth, float driven_m);

// Distance (m) and direction (rad, odometry frame) from the robot to the estimate.
float ekf_range(const ekf_t *e, float rx, float ry);
float ekf_bearing(const ekf_t *e, float rx, float ry);

// Overall position uncertainty (m): sqrt of the larger eigenvalue of P.
// Small -> drive toward the estimate; large -> probe in a new direction.
float ekf_sigma(const ekf_t *e);

// Distance implied by an RSSI value through the model (m), for arrival checks.
float ekf_rssi_to_m(const ekf_t *e, float rssi);
