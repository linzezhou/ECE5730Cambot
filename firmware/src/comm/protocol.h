// protocol.h - frame format shared by the car and every client (web page, UDP, BLE)
//
// The same binary frame is used on all three links, so the car has one decoder:
//
//   [0] 0xAA  [1] 0x55        start of frame
//   [2] seq                   sequence number, 0..255, wraps around
//   [3] type                  message type (MSG_*)
//   [4] len                   payload length
//   [5 .. 5+len-1]            payload (multi-byte fields are little-endian)
//   [5+len] [6+len]           CRC-16/CCITT-FALSE over bytes [2 .. end of payload], big-endian
//
// Downlink (client -> car):
//   0x01 CMD_VEL     int16 v_mm_s, int16 w_mrad_s                       (len 4)
//                    + uint32 t_ms (sender clock) + uint16 session id     (len 10)   [fix]
//        With t_ms the car drops commands that sat in a queue (TCP backlog): it keeps the
//        smallest (arrival - t_ms) as the normal latency and refuses anything more than
//        CMD_STALE_MS later than that. Clocks need not agree. len 4 is still accepted.
//        One baseline per session (random id per page load). A session that stays late
//        stays refused; a new session takes over only after the current one is quiet 500 ms.
//   0x02 CMD_STOP    no payload                                          (len 0)
//   0x03 CMD_RECALL  no payload                                          (len 0)
//                    or uint32 t_ms + uint16 session id, like CMD_VEL     (len 6)    [fix]
//        Sent at 20 Hz while recall is active; it doubles as the heartbeat.
//        Sending CMD_VEL or CMD_STOP again ends recall.
//   A client must send at >= 10 Hz (20 Hz recommended); after 200 ms of silence the car stops.
//   0x04 CMD_GIMBAL  uint8 mode, int16 pitch_ddeg, int16 roll_ddeg        (len 5)   [gimbal]
//        mode 0 = constant angle: camera held level (pitch 0, roll 0; the boot default),
//                 the angle fields are ignored
//        mode 1 = set angle: camera held at pitch / roll (0.1 deg, 0 = level, + = the IMU's
//                 positive direction), clamped to +/-GIMBAL_PITCH_MAX / GIMBAL_ROLL_MAX
//        Independent of driving: no heartbeat, no arbitration, works with the car stopped.
//        Send on change (the web page sends every 100 ms while a slider moves).
//
// Uplink (car -> client):
//   0x81 STATUS, len 13 (older firmware sent 4 / 10 / 12; readers check len).
//   Whole frame = 7 + 13 = 20 bytes, which is the BLE notification limit (ATT MTU 23 - 3).
//     [0]     uint8  state       0 NORMAL / 1 BACKING / 2 HOLD / 3 TIMEOUT
//     [1]     uint8  flags       FLAG_* below
//     [2..3]  uint16 dist_mm     fused front distance (min of ultrasonic and ToF), 0xFFFF = none
//     [4]     int8   rssi_raw    BLE RSSI (dBm), 127 = none
//     [5]     int8   rssi_filt   Kalman-filtered RSSI (dBm), 127 = none
//     [6..7]  uint16 phone_cm    estimated distance to the phone (cm), 0xFFFF = none
//     [8..9]  uint16 tof_mm      front VL6180 (mm), 0xFFFF = none
//     [10]    uint8  right_cm    right ultrasonic (cm), 255 = none
//     [11]    uint8  rear_mm     rear VL6180 (mm), 255 = none
//     [12]    uint8  recall      recall state, see nav_state_t
//
//   0x82 TELEM, len 13, web page only (Wi-Fi), 10 Hz.                    [web]
//     [0..1]  int16  v_mm_s      measured speed from the wheel encoders
//     [2..3]  int16  x_cm        odometry pose (origin = where the car booted)
//     [4..5]  int16  y_cm
//     [6..7]  int16  th_ddeg     heading, 0.1 deg, left positive
//     [8..9]  int16  phone_x_cm  EKF phone estimate (valid if TELEM_EKF_OK)
//     [10..11]int16  phone_y_cm
//     [12]    uint8  tflags      TELEM_* below
//
//   0x83 GIMBAL, len 10, web page only (Wi-Fi), 10 Hz.                    [gimbal]
//     [0]     uint8  gflags      GIMBAL_F_* below
//     [1]     uint8  mode        0 constant angle (level) / 1 set angle / 2 other (console)
//     [2..3]  int16  pitch_ddeg  camera pitch now, 0.1 deg (from the camera IMU)
//     [4..5]  int16  roll_ddeg   camera roll now
//     [6..7]  int16  pitch_tgt   target, 0.1 deg
//     [8..9]  int16  roll_tgt
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define PROTO_SOF0 0xAA
#define PROTO_SOF1 0x55
#define PROTO_HDR_LEN 5
#define PROTO_CRC_LEN 2
#define PROTO_MAX_PAYLOAD 32
#define PROTO_MAX_FRAME (PROTO_HDR_LEN + PROTO_MAX_PAYLOAD + PROTO_CRC_LEN)

enum {
    MSG_CMD_VEL    = 0x01,
    MSG_CMD_STOP   = 0x02,
    MSG_CMD_RECALL = 0x03,
    MSG_CMD_GIMBAL = 0x04,   // [gimbal]
    MSG_STATUS     = 0x81,
    MSG_TELEM      = 0x82,   // [web]
    MSG_GIMBAL     = 0x83,   // [gimbal]
};

// STATUS.flags
#define FLAG_LINK_OK      (1u << 0)  // a valid command arrived within the last 200 ms
#define FLAG_OBSTACLE     (1u << 1)  // front obstacle inside the stop threshold
#define FLAG_SENSOR_OK    (1u << 2)  // front range is valid
#define FLAG_SIDE_OBST    (1u << 3)  // right side blocked (< 20 cm)
#define FLAG_TOF_OK       (1u << 4)  // front VL6180 has a valid reading
#define FLAG_REAR_OBST    (1u << 5)  // rear blocked (< 8 cm); reversing is disabled
#define FLAG_STOP_LATCHED (1u << 6)  // [fix] stopped by CMD_STOP; a zero-speed CMD_VEL releases it

// TELEM.tflags                                                           [web]
#define TELEM_STALL       (1u << 0)  // the wheel guard stopped the car in the last 3 s
#define TELEM_EKF_OK      (1u << 1)  // recall is on and the phone estimate exists

// CMD_GIMBAL limits (also on the web page sliders)                       [gimbal]
#define GIMBAL_PITCH_MAX  90.0f      // deg
#define GIMBAL_ROLL_MAX   45.0f      // deg

// GIMBAL.gflags                                                          [gimbal]
#define GIMBAL_F_RUNNING  (1u << 0)  // boot calibration finished, drive loop running
#define GIMBAL_F_PITCH_OK (1u << 1)  // pitch axis calibrated
#define GIMBAL_F_ROLL_OK  (1u << 2)  // roll axis calibrated
#define GIMBAL_F_CAM_IMU  (1u << 3)  // camera MPU6050 read OK (last sample)
#define GIMBAL_F_BASE_IMU (1u << 4)  // base MPU6050 read OK (last sample)
#define GIMBAL_F_HOLDING  (1u << 5)  // both axes in closed-loop hold (mode 6)
#define GIMBAL_F_PENDING  (1u << 6)  // a web command is waiting for the gimbal to accept it

typedef struct {
    uint8_t seq;
    uint8_t type;
    uint8_t len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_frame_t;

uint16_t proto_crc16(const uint8_t *data, size_t n);

// Returns the number of bytes written to out, or 0 if it does not fit.
size_t proto_encode(const proto_frame_t *f, uint8_t *out, size_t out_cap);

// Decodes exactly one frame. UDP datagrams, WebSocket messages and BLE writes all keep
// message boundaries, so no stream re-assembly is needed.
bool proto_decode(const uint8_t *buf, size_t n, proto_frame_t *f);

// Little-endian helpers
static inline int16_t  rd_i16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }
static inline uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline void wr_u16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
