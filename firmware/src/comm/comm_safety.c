// comm_safety.c - communication + safety module: two FreeRTOS tasks on core 1
//
//   comm task, 10 Hz                       safety task, 50 Hz
//   ----------------                       ------------------
//   Wi-Fi AP + DHCP + UDP + web server     read sensors (ultrasonic, VL6180)
//   BLE GATT server                        take latest command from cmd_q
//   RSSI -> Kalman filter -> distance      recall (if active) -> desired v, w
//   status frame to every client           safety state machine -> safe v, w
//   console statistics every 5 s           rear guard -> chassis_set_velocity()
//                                          buzzer alerts
//
// Frames arrive in three contexts: UDP and WebSocket in the lwIP thread, BLE in BTstack
// context. All of them go through handle_frame(): decode + CRC check, arbiter (under a mutex,
// since two contexts call it), then xQueueOverwrite() into a length-1 queue. The safety task
// therefore always sees only the newest command and never blocks on the network.
//
// Values passed from the safety task to the comm task (g_*) are single 8/16-bit variables
// written by one task and read by the other, so plain volatile is enough. The RSSI values go
// the other way (comm writes, safety reads for recall) with the same rule.
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "nav.h"
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "comm_safety.h"
#include "protocol.h"
#include "link_arbiter.h"
#include "rssi_filter.h"
#include "safety_logic.h"
//#include "recall.h"
#include "sensors.h"
#include "buzzer.h"
#include "ble_link.h"
#include "chassis_if.h"
#include "dhcpserver.h"
#include "web_server.h"
#include "odometry.h"           // [odom]
#include "tasks/wheel_loop.h"   // [odom] encoder counts
#include "tasks/motion.h"       // [web] wheel-guard stall count
#include "gimbal.h"             // [gimbal] lib/foc_control: gimbal_command / gimbal_get_status
#include "i2c_bus.h"            // [recover] i2c_bus_recoveries

// ---------------- configuration ----------------
#define COMM_CORE_MASK     (1u << 1)          // both tasks on core 1, core 0 is the chassis loop
#define SAFETY_PERIOD_MS   20                 // 50 Hz
#define US_CYCLE           6                  // ultrasonics take turns: each fires once per 6 periods
                                              // (120 ms), front at period 0, right at period 3 (60 ms apart)
#define SIDE_BLOCK_MM      100                // right side closer than 20 cm = blocked
#define SIDE_CLEAR_MM      160                // cleared only beyond 26 cm (hysteresis)
#define REAR_BLOCK_MM      80                 // rear closer than 8 cm: no reversing
#define STATUS_PERIOD_MS   100                // 10 Hz status
#define STATS_EVERY        30                 // console statistics every 50 status periods (5 s)

#define SAFETY_PRIO        (tskIDLE_PRIORITY + 4)
#define COMM_PRIO          (tskIDLE_PRIORITY + 2)

// ---------------- shared state ----------------
#define CMD_V_MAX 0.5f   // [fix] m/s,   same as the web page's top speed slider
#define CMD_W_MAX 2.0f   // [fix] rad/s, same as the web page's WMAX
enum { CMD_KIND_VEL = 0, CMD_KIND_STOP, CMD_KIND_RECALL }; 
typedef struct { float v, w; uint8_t kind; } vel_cmd_t;

static QueueHandle_t cmd_q;                     // length 1 + xQueueOverwrite: only the newest command

// safety -> comm, for the status frame and the console
static volatile uint8_t  g_state, g_flags;
static volatile uint16_t g_dist_mm  = 0xFFFF;   // fused front distance
static volatile uint16_t g_us_mm    = 0xFFFF;   // front ultrasonic
static volatile uint16_t g_tof_mm   = 0xFFFF;   // front VL6180
static volatile uint16_t g_right_mm = 0xFFFF;   // right ultrasonic
static volatile uint16_t g_rear_mm  = 0xFFFF;   // rear VL6180
static volatile bool     g_side;                // right side blocked (debounced)
static volatile bool     g_rear;                // rear blocked
static volatile int16_t  g_ekf_x_cm, g_ekf_y_cm;  // [web] phone estimate, copied by the safety task
static volatile bool     g_ekf_ok;
static volatile uint8_t  g_recall;              // recall_state_t
static nav_t             nv;                   
static rssi_kf_t         rssi_kf;
static volatile int8_t   rssi_raw;              // latest raw reading (dBm)
static volatile float    rssi_filt;             // filtered (dBm)
static volatile float    phone_dist_m;          // estimated distance to the phone (m)
static volatile bool     rssi_have;             // estimate valid
static uint32_t          rssi_last_t;           // time of the last reading fed to the filter

// links
static struct udp_pcb   *pcb;
static ip_addr_t         peer_addr;             // last UDP sender gets the status frames
static u16_t             peer_port;
static volatile bool     have_peer;
static arbiter_t         arb;
static SemaphoreHandle_t arb_mutex;             // arbiter is called from lwIP and BTstack contexts

// [fix] Stale-command filter for timestamped CMD_VEL (see protocol.h). Per link, under arb_mutex.
#define CMD_STALE_MS     150     // later than the latency baseline by more than this: queued, drop
#define CMD_HANDOVER_MS  500     // a new session takes over only after the current one is quiet this long
// [fix] One latency baseline per sender session (the page picks a random id when it loads).
// No time-based resync: a session that stays late stays refused, the car stays stopped.
// Leftover frames of an older session cannot take control back while the current one talks.
typedef struct { bool have; uint16_t sid; int32_t base; uint32_t last_rx, leak_ms; } lat_t;
static lat_t lat[LINK_COUNT];

// Returns false if the command waited in a queue too long, or belongs to another session.
static bool cmd_fresh(link_id_t link, uint16_t sid, uint32_t t_sender, uint32_t now) {
    lat_t *L = &lat[link];
    int32_t off = (int32_t)(now - t_sender);            // latency + unknown clock offset
    if (!L->have || sid != L->sid) {
        if (L->have && now - L->last_rx < CMD_HANDOVER_MS) return false;   // current session active
        L->have = true; L->sid = sid; L->base = off; L->leak_ms = now;     // new session
    }
    L->last_rx = now;
    if (now - L->leak_ms >= 1000) { L->base += 1; L->leak_ms = now; }   // follow slow clock drift
    int32_t d = off - L->base;
    if (d < 0) { L->base = off; d = 0; }                // faster than ever: lower the baseline
    return d <= CMD_STALE_MS;
}
static volatile uint32_t rx_bad;                // frames rejected by the decoder
static volatile uint32_t stale_drop;            // [fix] timestamped commands dropped as queued

// [gimbal] Newest CMD_GIMBAL. The receive paths (lwIP / BTstack threads, small stacks) only
// record it; comm_task turns it into gimbal_command() text, which parses floats with sscanf.
// seq counts requests; each axis remembers the last seq the gimbal accepted, so an axis that
// is still calibrating (or a full gimbal queue) is retried on the next period.
static struct {
    uint32_t seq;
    uint8_t  mode;                  // 0 constant angle (level), 1 set angle
    float    pitch, roll;           // deg (set-angle mode)
} gim_req;
static uint32_t gim_done_p, gim_done_r;   // comm_task only
static uint32_t gim_fwd_ok, gim_fwd_rej;  // [debug] gimbal_command() accepted / refused (comm_task only)
static volatile bool     stop_req;              // [fix] a STOP arrived (kept outside the 1-slot queue)
static bool              stop_latched;          // [fix] safety task only: no motion until released

// Default chassis output: prints twice a second. The chassis code overrides it.
__attribute__((weak)) void chassis_set_velocity(float v, float w) {
    static uint32_t n;
    if ((n++ % 25) == 0) printf("[chassis stub] v=%.2f w=%.2f\n", v, w);
}
// [fix] Default hard stop: falls back to a zero speed. The chassis code overrides it.
__attribute__((weak)) void chassis_stop(void) {
    chassis_set_velocity(0.0f, 0.0f);
}

// =====================================================================================
// Receiving: one path for all three links
// =====================================================================================

// Returns true if the frame was executed.
static bool handle_frame(link_id_t link, const uint8_t *buf, size_t n) {
    proto_frame_t f;
    if (!proto_decode(buf, n, &f)) { rx_bad++; return false; }

    vel_cmd_t c = {0, 0, CMD_KIND_VEL};
    bool stamped = false;                       // [fix]
    uint32_t t_sender = 0;
    uint16_t sid = 0;
    if (f.type == MSG_CMD_VEL && (f.len == 4 || f.len == 10)) {
        if (f.len == 10) {                      // [fix] + send time + session id
            stamped = true;
            t_sender = (uint32_t)f.payload[4] | ((uint32_t)f.payload[5] << 8) |
                       ((uint32_t)f.payload[6] << 16) | ((uint32_t)f.payload[7] << 24);
            sid = rd_u16(&f.payload[8]);
        }
        c.v = rd_i16(&f.payload[0]) / 1000.0f;   // mm/s   -> m/s
        c.w = rd_i16(&f.payload[2]) / 1000.0f;   // mrad/s -> rad/s
        c.v = fmaxf(-CMD_V_MAX, fminf(CMD_V_MAX, c.v));   // [fix] UDP/BLE bypass the page's limits
        c.w = fmaxf(-CMD_W_MAX, fminf(CMD_W_MAX, c.w));
    } else if (f.type == MSG_CMD_STOP) {
        c.kind = CMD_KIND_STOP;
    } else if (f.type == MSG_CMD_RECALL) {
        c.kind = CMD_KIND_RECALL;                // speed comes from the recall logic
        if (f.len == 6) {                        // [fix] send time + session id, like CMD_VEL
            stamped = true;
            t_sender = (uint32_t)f.payload[0] | ((uint32_t)f.payload[1] << 8) |
                       ((uint32_t)f.payload[2] << 16) | ((uint32_t)f.payload[3] << 24);
            sid = rd_u16(&f.payload[4]);
        }
    } else if (f.type == MSG_CMD_GIMBAL && f.len == 5) {   // [gimbal] not a drive command:
        float p = rd_i16(&f.payload[1]) / 10.0f;             // no arbiter, no heartbeat
        float r = rd_i16(&f.payload[3]) / 10.0f;
        taskENTER_CRITICAL();
        gim_req.mode  = f.payload[0] == 1 ? 1 : 0;
        gim_req.pitch = fmaxf(-GIMBAL_PITCH_MAX, fminf(GIMBAL_PITCH_MAX, p));   // UDP/BLE bypass the page
        gim_req.roll  = fmaxf(-GIMBAL_ROLL_MAX,  fminf(GIMBAL_ROLL_MAX,  r));
        gim_req.seq++;
        taskEXIT_CRITICAL();
        return true;
    } else {
        rx_bad++;
        return false;
    }

    uint32_t now = to_ms_since_boot(get_absolute_time());
    xSemaphoreTake(arb_mutex, portMAX_DELAY);
    if (stamped && !cmd_fresh(link, sid, t_sender, now)) {   // [fix] queued too long: not a heartbeat either
        stale_drop++;
        xSemaphoreGive(arb_mutex);
        return false;
    }
    bool take = arbiter_accept(&arb, link, f.seq, now);
    // [fix] STOP always wins, whatever its sequence number: another page or client counts
    // from 0 on its own, and stopping twice is harmless. Only motion commands are arbitrated.
    if (c.kind == CMD_KIND_STOP) { take = true; stop_req = true; }   // [fix] cannot be overwritten
    if (take) xQueueOverwrite(cmd_q, &c);   // [fix] enqueue inside the lock so an older frame
    xSemaphoreGive(arb_mutex);              //       accepted on the other link cannot overwrite a newer one
    return take;
}

// UDP datagram (lwIP thread)
static void udp_rx_cb(void *arg, struct udp_pcb *upcb, struct pbuf *p,
                      const ip_addr_t *addr, u16_t port) {
    (void)arg; (void)upcb;
    if (!p) return;
    uint8_t buf[PROTO_MAX_FRAME];
    size_t n = p->tot_len;
    if (n <= sizeof(buf)) {
        pbuf_copy_partial(p, buf, (u16_t)n, 0);
        handle_frame(LINK_WIFI, buf, n);
        ip_addr_copy(peer_addr, *addr);          // remember the sender even for duplicates
        peer_port = port;
        have_peer = true;
    } else {
        rx_bad++;
    }
    pbuf_free(p);
}

// WebSocket message from the web page (lwIP thread). The page is on Wi-Fi too.
static void web_rx(const uint8_t *data, size_t len) {
    handle_frame(LINK_WIFI, data, len);
}

// BLE write (BTstack context)
static void ble_rx(const uint8_t *data, size_t len) {
    handle_frame(LINK_BLE, data, len);
}

// =====================================================================================
// comm task
// =====================================================================================

static void send_status(void) {
    static uint8_t seq;
    // The whole frame must fit one BLE notification (20 bytes): 13 payload + 7 framing = 20.
    proto_frame_t f = { .seq = seq++, .type = MSG_STATUS, .len = 13 };
    f.payload[0] = g_state;
    f.payload[1] = g_flags;
    wr_u16(&f.payload[2], g_dist_mm);
    f.payload[4] = rssi_have ? (uint8_t)rssi_raw : (uint8_t)127;            // 127 = "not available" in HCI
    f.payload[5] = rssi_have ? (uint8_t)(int8_t)lroundf(rssi_filt) : (uint8_t)127;
    wr_u16(&f.payload[6], rssi_have ? (uint16_t)lroundf(phone_dist_m * 100.0f) : 0xFFFF);
    wr_u16(&f.payload[8], g_tof_mm);
    f.payload[10] = (g_right_mm == 0xFFFF || g_right_mm >= 2540) ? 255 : (uint8_t)(g_right_mm / 10);  // cm
    f.payload[11] = (g_rear_mm  == 0xFFFF || g_rear_mm  >= 255)  ? 255 : (uint8_t)g_rear_mm;          // mm
    f.payload[12] = g_recall;

    uint8_t buf[PROTO_MAX_FRAME];
    size_t n = proto_encode(&f, buf, sizeof(buf));
    if (!n) return;

    if (have_peer) {
        cyw43_arch_lwip_begin();             // lwIP raw API from a normal task needs the lock
        struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)n, PBUF_RAM);
        if (p) {
            memcpy(p->payload, buf, n);
            udp_sendto(pcb, p, &peer_addr, peer_port);
            pbuf_free(p);
        }
        cyw43_arch_lwip_end();
    }
    ble_link_send(buf, n);                   // only sent if a BLE client subscribed
    web_server_broadcast(buf, n);            // every open web page
}

// [web] Extra telemetry for the web page: real speed, pose, phone estimate, wheel stall.
// Too big to share one 20-byte BLE notification with STATUS, so it goes to the web page only.
static int16_t to_i16(float v) {
    return v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : (int16_t)lroundf(v);
}
static void send_telem(void) {
    static uint8_t seq;
    static uint32_t last_stalls, t_stall;
    uint32_t now = to_ms_since_boot(get_absolute_time());

    wheel_state_t ws = wheel_loop_get_state();
    float v = 0.5f * (ws.speed_l + ws.speed_r) * WHEEL_RADIUS_M;        // m/s
    odom_pose_t p = odom_get_pose();
    motion_status_t m = motion_get_status();
    if (m.stalls != last_stalls) { last_stalls = m.stalls; t_stall = now; }
    bool stall = t_stall != 0 && now - t_stall < 3000;

    proto_frame_t f = { .seq = seq++, .type = MSG_TELEM, .len = 13 };
    wr_u16(&f.payload[0],  (uint16_t)to_i16(v * 1000.0f));
    wr_u16(&f.payload[2],  (uint16_t)to_i16(p.x * 100.0f));
    wr_u16(&f.payload[4],  (uint16_t)to_i16(p.y * 100.0f));
    wr_u16(&f.payload[6],  (uint16_t)to_i16(p.th * 572.958f));          // rad -> 0.1 deg
    wr_u16(&f.payload[8],  (uint16_t)g_ekf_x_cm);
    wr_u16(&f.payload[10], (uint16_t)g_ekf_y_cm);
    f.payload[12] = (stall ? TELEM_STALL : 0) | (g_ekf_ok ? TELEM_EKF_OK : 0);

    uint8_t buf[PROTO_MAX_FRAME];
    size_t n = proto_encode(&f, buf, sizeof(buf));
    if (n) web_server_broadcast(buf, n);
}

// [gimbal] Forward the newest CMD_GIMBAL to the gimbal (comm_task, every status period).
static void gimbal_forward(void) {
#ifndef CAMBOT_WHEEL_MARKER             // marker builds do not start the gimbal
    taskENTER_CRITICAL();
    uint32_t seq = gim_req.seq;
    uint8_t  mode = gim_req.mode;
    float    p = gim_req.pitch, r = gim_req.roll;
    taskEXIT_CRITICAL();
    if (mode == 0) p = r = 0.0f;        // constant angle = level
    char line[24];
    if (gim_done_p != seq) {
        snprintf(line, sizeof line, "f %.1f", (double)p);       // lowercase = pitch
        if (gimbal_command(line)) { gim_done_p = seq; gim_fwd_ok++; } else gim_fwd_rej++;
    }
    if (gim_done_r != seq) {
        snprintf(line, sizeof line, "F %.1f", (double)r);       // uppercase = roll
        if (gimbal_command(line)) { gim_done_r = seq; gim_fwd_ok++; } else gim_fwd_rej++;
    }
#endif
}

// [gimbal] 0x83 GIMBAL to the web page: real camera angles, targets, state.
static void send_gimbal(void) {
    static uint8_t seq;
    gimbal_status_t st;
    gimbal_get_status(&st);

    taskENTER_CRITICAL();
    uint32_t rseq = gim_req.seq;
    uint8_t  rmode = gim_req.mode;
    float    rp = gim_req.pitch, rr = gim_req.roll;
    taskEXIT_CRITICAL();

    float tp = st.pitch.target, tr = st.roll.target;
    uint8_t mode = (fabsf(tp) < 0.05f && fabsf(tr) < 0.05f) ? 0 : 2;     // console may set anything
    if (rseq != 0 && rmode == 1 && fabsf(tp - rp) < 0.05f && fabsf(tr - rr) < 0.05f) mode = 1;

    uint8_t fl = 0;
    if (st.running)                              fl |= GIMBAL_F_RUNNING;
    if (st.pitch.ready)                          fl |= GIMBAL_F_PITCH_OK;
    if (st.roll.ready)                           fl |= GIMBAL_F_ROLL_OK;
    if (st.cam_imu_ok)                           fl |= GIMBAL_F_CAM_IMU;
    if (st.base_imu_ok)                          fl |= GIMBAL_F_BASE_IMU;
    if (st.pitch.mode == 6 && st.roll.mode == 6) fl |= GIMBAL_F_HOLDING;
    if (gim_done_p != rseq || gim_done_r != rseq) fl |= GIMBAL_F_PENDING;

    proto_frame_t f = { .seq = seq++, .type = MSG_GIMBAL, .len = 10 };
    f.payload[0] = fl;
    f.payload[1] = mode;
    wr_u16(&f.payload[2], (uint16_t)to_i16(st.pitch.cam * 10.0f));
    wr_u16(&f.payload[4], (uint16_t)to_i16(st.roll.cam * 10.0f));
    wr_u16(&f.payload[6], (uint16_t)to_i16(tp * 10.0f));
    wr_u16(&f.payload[8], (uint16_t)to_i16(tr * 10.0f));

    uint8_t buf[PROTO_MAX_FRAME];
    size_t n = proto_encode(&f, buf, sizeof(buf));
    if (n) web_server_broadcast(buf, n);
}

// Feed each new BLE RSSI reading through the Kalman filter once.
static void update_rssi(void) {
    int8_t   r;
    uint32_t t;
    if (ble_link_get_rssi(&r, &t)) {
        if (!rssi_have || t != rssi_last_t) {        // new reading only
            rssi_raw     = r;
            rssi_last_t  = t;
            rssi_filt    = rssi_kf_update(&rssi_kf, (float)r);
            phone_dist_m = rssi_to_distance(rssi_filt, RSSI_DEFAULT_A, RSSI_DEFAULT_N);
            rssi_have    = true;
        }
    } else if (rssi_have) {                          // just disconnected: restart the filter
        rssi_have = false;
        rssi_kf_init(&rssi_kf, RSSI_DEFAULT_Q, RSSI_DEFAULT_R);
    }
}

static void print_stats(void) {
    static const char *LN[] = {"wifi", "ble"};
    static const char *VN[] = {"front", "rear"};
    uint32_t now = to_ms_since_boot(get_absolute_time());

    xSemaphoreTake(arb_mutex, portMAX_DELAY);
    uint32_t rw = arb.rx_count[LINK_WIFI], rb = arb.rx_count[LINK_BLE], dup = arb.dup_count;
    bool aw = arbiter_link_alive(&arb, LINK_WIFI, now);
    bool ab = arbiter_link_alive(&arb, LINK_BLE, now);
    link_id_t act = arbiter_active_link(&arb, now);
    xSemaphoreGive(arb_mutex);

    printf("[comm] wifi=%lu%s ble=%lu%s dup=%lu bad=%lu stale=%lu active=%s | state=%u dist=%umm\n",
           (unsigned long)rw, aw ? "(up)" : "", (unsigned long)rb, ab ? "(up)" : "",
           (unsigned long)dup, (unsigned long)rx_bad, (unsigned long)stale_drop,
           act < LINK_COUNT ? LN[act] : "none", g_state, g_dist_mm);
    {   // [debug] web gimbal path: frames received -> commands accepted / refused -> targets now
        gimbal_status_t st;
        gimbal_get_status(&st);
        printf("[gim] rx=%lu mode=%u req P%.1f R%.1f | fwd ok=%lu rej=%lu | target P%.1f R%.1f ready %d%d\n",
               (unsigned long)gim_req.seq, gim_req.mode, (double)gim_req.pitch, (double)gim_req.roll,
               (unsigned long)gim_fwd_ok, (unsigned long)gim_fwd_rej,
               (double)st.pitch.target, (double)st.roll.target, st.pitch.ready, st.roll.ready);
    }
    if (rssi_have)
        printf("[rssi] raw=%d filt=%.1f dist=%.2fm rejected=%u\n",
               rssi_raw, rssi_filt, phone_dist_m, rssi_kf.rejected);
    printf("[sens] front_us=%umm front_tof=%umm right=%umm%s rear=%umm%s\n",
           g_us_mm, g_tof_mm, g_right_mm, g_side ? "(BLOCKED)" : "",
           g_rear_mm, g_rear ? "(BLOCKED)" : "");
    if (g_recall != NAV_OFF)                  
        printf("[nav] state=%s legs=%u turns=%u avoids=%u stucks=%u rssi_avg=%.1f t=%lus\n",
               nav_state_name((nav_state_t)g_recall), nv.legs, nv.turns, nv.avoids, nv.stucks,
               nv.last_meas, (unsigned long)((now - nv.t_start) / 1000));
    if (g_recall != NAV_OFF) {                  // [web] where nav thinks the phone is
        const ekf_t *e = nav_ekf();
        printf("[ekf] phone=(%.2f,%.2f) sigma=%.2fm upd=%u rej=%u innov=%+.1fdB\n",
               e->px, e->py, ekf_sigma(e), e->updates, e->rejected, e->last_innov);
    }
    odom_pose_t p = odom_get_pose();   
    printf("[odom] x=%.2fm y=%.2fm th=%+.0fdeg\n", p.x, p.y, p.th * 57.3f);
    printf("[i2c] bus recoveries=%lu tof restarts=%lu\n",           // [recover]
           (unsigned long)i2c_bus_recoveries(), (unsigned long)vl6180_restarts());
    for (int i = 0; i < VL_COUNT; i++) {
        if (!vl6180_present(i)) { printf("[tof] %s absent\n", VN[i]); continue; }
        uint32_t nm, nv, nt, ni; uint8_t e, r;
        vl6180_debug(i, &nm, &nv, &nt, &e, &r, &ni);
        printf("[tof] %s meas=%lu valid=%lu timeout=%lu last_err=%u last_raw=%umm i2c_err=%lu\n",
               VN[i], (unsigned long)nm, (unsigned long)nv, (unsigned long)nt, e, r,
               (unsigned long)ni);
    }
}

static void comm_task(void *arg) {
    (void)arg;
    // With FreeRTOS, cyw43 must be initialised from a task after the scheduler has started.
    if (cyw43_arch_init()) {
        printf("[comm] cyw43 init failed\n");
        vTaskDelete(NULL);
    }
    {   // [perf] cyw43_arch_init() started lwIP's tcpip thread with no core affinity: keep it on
        // core 1 with the rest of the network code, away from the wheel loop and the gimbal on core 0.
        TaskHandle_t t = xTaskGetHandle("tcpip_thread");
        if (t) vTaskCoreAffinitySet(t, COMM_CORE_MASK);
        printf("[comm] tcpip_thread %s, prio %u\n", t ? "pinned to core 1" : "NOT FOUND",
               t ? (unsigned)uxTaskPriorityGet(t) : 0u);
    }
    cyw43_arch_enable_ap_mode(WIFI_AP_SSID, WIFI_AP_PASS, CYW43_AUTH_WPA2_AES_PSK);

    static ip_addr_t gw, mask;
    static dhcp_server_t dhcp;
    IP4_ADDR(ip_2_ip4(&gw), 192, 168, 4, 1);
    IP4_ADDR(ip_2_ip4(&mask), 255, 255, 255, 0);
    dhcp_server_init(&dhcp, &gw, &mask);

    cyw43_arch_lwip_begin();
    pcb = udp_new_ip_type(IPADDR_TYPE_ANY);
    udp_bind(pcb, IP_ANY_TYPE, COMM_UDP_PORT);
    udp_recv(pcb, udp_rx_cb, NULL);
    cyw43_arch_lwip_end();

    printf("[comm] AP \"%s\" up, listening on 192.168.4.1:%d\n", WIFI_AP_SSID, COMM_UDP_PORT);

    web_server_init(web_rx);
    ble_link_init(ble_rx);
    rssi_kf_init(&rssi_kf, RSSI_DEFAULT_Q, RSSI_DEFAULT_R);

    TickType_t last = xTaskGetTickCount();
    uint32_t k = 0;
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(STATUS_PERIOD_MS));
        update_rssi();
        send_status();
        send_telem();                        // [web]
        gimbal_forward();                    // [gimbal] web / UDP / BLE angle -> gimbal queue
        send_gimbal();                       // [gimbal] 0x83 to the web page
        if ((++k % STATS_EVERY) == 0) print_stats();
    }
}

// =====================================================================================
// safety task
// =====================================================================================

typedef struct {
    bool     us_ok, tof_ok, right_ok, rear_ok;
    uint16_t us, tof, right, rear;     // mm, 0xFFFF when invalid
    bool     front_ok;                 // either front sensor valid
    uint16_t front_mm;                 // nearer of the two front sensors
    bool     front_new;                // [fix] front_mm comes from a measurement not seen before
} sensor_snapshot_t;

static void read_sensors(uint32_t tick, sensor_snapshot_t *s) {
    uint32_t phase = tick % US_CYCLE;
    if (phase == 0) ultrasonic_trigger(US_FRONT);
    if (phase == 3) ultrasonic_trigger(US_RIGHT);
    vl6180_poll();

    s->us = s->tof = s->right = s->rear = 0xFFFF;
    uint32_t us_stamp = 0;
    s->us_ok    = ultrasonic_get_sample(US_FRONT, &s->us, &us_stamp);   // [fix] one snapshot
    s->tof_ok   = vl6180_get_mm(VL_FRONT, &s->tof);
    s->right_ok = ultrasonic_get_mm(US_RIGHT, &s->right);
    s->rear_ok  = vl6180_get_mm(VL_REAR, &s->rear);

    // Front: ultrasonic sees far but has a blind zone up close; the ToF is precise up close but
    // only reaches ~20 cm. Taking the nearer one is the conservative choice.
    s->front_mm = 0xFFFF;
    if (s->us_ok) s->front_mm = s->us;
    if (s->tof_ok && s->tof < s->front_mm) s->front_mm = s->tof;
    s->front_ok = s->us_ok || s->tof_ok;

    // [fix] Is front_mm a new measurement? Look at the sensor it came from.
    static uint32_t prev_us_stamp, prev_tof_stamp;
    uint32_t tof_stamp = vl6180_stamp(VL_FRONT);   // [fix] us_stamp came with the distance above
    bool us_new = us_stamp != prev_us_stamp, tof_new = tof_stamp != prev_tof_stamp;
    prev_us_stamp = us_stamp; prev_tof_stamp = tof_stamp;
    bool from_tof = s->tof_ok && (!s->us_ok || s->tof < s->us);
    s->front_new = s->front_ok && (from_tof ? tof_new : us_new);
}

// Copy the latest values out for the comm task.
static void publish(const safety_t *s, const sensor_snapshot_t *sn, bool side, bool rear_blocked) {
    uint8_t fl = 0;
    if (s->state != SAFE_TIMEOUT) fl |= FLAG_LINK_OK;
    if (s->obstacle)              fl |= FLAG_OBSTACLE;
    if (s->sensor_ok)             fl |= FLAG_SENSOR_OK;
    if (side)                     fl |= FLAG_SIDE_OBST;
    if (sn->tof_ok)               fl |= FLAG_TOF_OK;
    if (rear_blocked)             fl |= FLAG_REAR_OBST;
    if (stop_latched)             fl |= FLAG_STOP_LATCHED;   // [fix]
    g_state    = (uint8_t)s->state;
    g_us_mm    = sn->us_ok ? sn->us : 0xFFFF;
    g_tof_mm   = sn->tof_ok ? sn->tof : 0xFFFF;
    g_right_mm = sn->right_ok ? sn->right : 0xFFFF;
    g_rear_mm  = sn->rear_ok ? sn->rear : 0xFFFF;
    g_side     = side;
    g_rear     = rear_blocked;
    g_flags    = fl;
    g_dist_mm  = s->dist_mm;
    g_recall   = (uint8_t)nv.state;
    const ekf_t *e = nav_ekf();                 // [web] copy the estimate for the comm task
    g_ekf_ok   = nav_active(&nv) && e->init;
    g_ekf_x_cm = to_i16(e->px * 100.0f);
    g_ekf_y_cm = to_i16(e->py * 100.0f);
}

static void safety_task(void *arg) {
    (void)arg;
    static safety_t s;
    safety_init(&s);
    nav_init(&nv);
    ultrasonic_init();
    vl6180_init();                       // a missing sensor is reported once, then skipped
    buzzer_init();
    {   // [odom] boot position = origin
        wheel_state_t ws = wheel_loop_get_state();
        odom_init(ws.count_l, ws.count_r);
    }

    TickType_t last = xTaskGetTickCount();
    uint32_t tick = 0;
    safe_state_t   prev_state = SAFE_TIMEOUT;
    nav_state_t prev_nav = NAV_OFF;             
    bool side = false;

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SAFETY_PERIOD_MS));
        uint32_t now = to_ms_since_boot(get_absolute_time());

        // 0. [odom] dead reckoning from the wheel encoders
        wheel_state_t ws = wheel_loop_get_state();
        odom_update(ws.count_l, ws.count_r);

        // 1. newest command. Any valid frame, recall included, counts as the heartbeat.
        vel_cmd_t c;
        bool got = xQueueReceive(cmd_q, &c, 0) == pdTRUE;
        // [fix] A STOP is also flagged outside the 1-slot queue: a motion frame that arrived
        // after it (and overwrote it in the queue) cannot make us miss it.
        if (stop_req) {
            stop_req = false;
            c = (vel_cmd_t){0, 0, CMD_KIND_STOP};
            got = true;
        }
        if (got) {
            // [fix] Stop latch: after a STOP no client can drive or recall until a zero-speed
            // command arrives (stick back in the middle). Frames still count as the heartbeat.
            if (c.kind == CMD_KIND_STOP) {
                stop_latched = true;
            } else if (stop_latched) {
                if (c.kind == CMD_KIND_VEL && c.v == 0.0f && c.w == 0.0f) stop_latched = false;
                else c = (vel_cmd_t){0, 0, CMD_KIND_STOP};
            }
            safety_on_cmd(&s, c.v, c.w, now);
            if (c.kind == CMD_KIND_STOP) safety_stop(&s);   // [fix] STOP interrupts auto-reverse
            if (c.kind == CMD_KIND_RECALL) {
                if (!nav_active(&nv)) nav_start(&nv, now);       // [nav]
            } else if (nav_active(&nv)) {
                nav_stop(&nv);                   // joystick or stop button ends recall
            }
        }

        // 2. sensors
        sensor_snapshot_t sn;
        read_sensors(tick++, &sn);
        if (sn.right_ok && sn.right < SIDE_BLOCK_MM)        side = true;    // hysteresis
        else if (!sn.right_ok || sn.right > SIDE_CLEAR_MM)  side = false;
        bool rear_blocked = sn.rear_ok && sn.rear < REAR_BLOCK_MM;

        // 3. [nav] recall: its output replaces the received command
        odom_pose_t pose = odom_get_pose();
        if (nav_active(&nv)) {
            bool link_ok = s.ever_got_cmd && (now - s.last_cmd_ms) <= SAFE_CMD_TIMEOUT_MS;
            if (!link_ok) {
                nav_stop(&nv);                   // phone gone: leave recall (safety stops the car)
            } else {
                int8_t r = 0; uint32_t rt = 0;
                bool r_ok = ble_link_get_rssi(&r, &rt);          // newest reading, every 20 ms
                uint32_t age = (int32_t)(now - rt) < 0 ? 0 : now - rt;
                nav_input_t in = {
                    .pose        = pose,
                    .rssi_ok     = r_ok,
                    .rssi_age_ms = r_ok ? age : 0xFFFFFFFFu,
                    .rssi_t_ms   = rt,              // [fix] nav spots new samples by this
                    .rssi_raw    = r,
                    .front_ok    = sn.front_ok,
                    .front_mm    = sn.front_mm,
                    .front_new   = sn.front_new,    // [fix]
                    .right_ok    = sn.right_ok,
                    .right_mm    = sn.right,
                    // [fix] BACKING only. In HOLD safety still allows turning and reversing, so
                    // nav must keep running there to turn away; pausing it deadlocked both.
                    .safety_busy = (s.state == SAFE_BACKING),
                };
                nav_step(&nv, now, &in, &s.cmd_v, &s.cmd_w);
            }
        }
        if (nv.state != prev_nav)
            printf("[nav] %s -> %s  pose=(%.2f,%.2f,%+.0fdeg) rssi_avg=%.1f front=%umm\n",
                   nav_state_name(prev_nav), nav_state_name(nv.state),
                   pose.x, pose.y, pose.th * 57.3f, nv.last_meas, sn.front_mm);

        // 4. safety state machine (always on: timeout, auto-reverse, hold)
        float v, w;
        s.sample_new = sn.front_new;            // [fix] count new measurements only
        safety_step(&s, now, sn.front_ok, sn.front_mm, &v, &w);

        // 5. rear guard: no reversing into something behind, including the auto-reverse
        bool rear_stop = rear_blocked && v < 0.0f;
        if (rear_stop) v = 0.0f;
        // [fix] Without a link (TIMEOUT) send one zero on entry, then go quiet: motion's own
        // 100 ms TTL keeps the car stopped, and the serial console can drive it meanwhile
        // instead of being overwritten by a zero every 20 ms.
        if (s.state != SAFE_TIMEOUT || prev_state != SAFE_TIMEOUT) {
            // [fix] Latched STOP: cut the motor power (PWM 0 + standby) instead of a zero-speed
            // setpoint, which needs working encoders: with a speed reading stuck near 0 the PI
            // kept its integrator and the wheels kept turning.
            // [stop] A zero command (stick released, hold, link lost) also cuts the power: a zero
            // speed setpoint left the PI correcting small errors and the car crept off its spot.
            if (stop_latched || (v == 0.0f && w == 0.0f)) chassis_stop();
            else                                         chassis_set_velocity(v, w);
        }

        // 6. buzzer: [simple] only the repeating beep while the car reverses (driver or auto-reverse).
        // The one-shot alerts (boot, blocked, link lost, rear, recall) are no longer played.
        buzzer_set_reversing(v < 0.0f);
        buzzer_update(now);
        prev_state = s.state;
        prev_nav = nv.state;

        // 7. hand the results to the comm task
        publish(&s, &sn, side, rear_blocked);
    }
}

// =====================================================================================

void comm_safety_start(void) {
    cmd_q = xQueueCreate(1, sizeof(vel_cmd_t));
    arb_mutex = xSemaphoreCreateMutex();
    arbiter_init(&arb);

    TaskHandle_t h;
    xTaskCreate(safety_task, "safety", 1024, NULL, SAFETY_PRIO, &h);
    vTaskCoreAffinitySet(h, COMM_CORE_MASK);
    xTaskCreate(comm_task, "comm", 2048, NULL, COMM_PRIO, &h);
    vTaskCoreAffinitySet(h, COMM_CORE_MASK);
}
