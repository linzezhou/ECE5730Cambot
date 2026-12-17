// link_arbiter.h - Wi-Fi / BLE dual-link arbitration
//
// The phone sends every command on both links with the same sequence number. The car may
// receive it on both, on one, or (when a link drops) on neither. The arbiter decides whether
// a frame should be executed and which link is currently usable.
//
// Rules (each one has a test in tests/test_arbiter.c):
//   1. De-duplication: a given seq is executed once. The late copy from the other link is
//      dropped and counted in dup_count.
//   2. Only newer frames are executed; older ones are dropped (also counted as dup).
//   3. seq is 8 bits and wraps 255 -> 0. "Newer" means (int8_t)(seq - last) is in 1..127,
//      so 0 is newer than 255.
//   4. Resync: if nothing was executed for ARB_RESYNC_MS (e.g. the app restarted and seq
//      starts again from 0), the next frame is accepted whatever its seq.
//   5. A link is alive if it delivered any frame (duplicates included) within ARB_LINK_TIMEOUT_MS.
//   6. Active link: Wi-Fi if alive (lower latency), else BLE if alive, else LINK_NONE.
//   7. rx_count[] counts every frame per link; dup_count counts dropped frames.
//
// Time is passed in by the caller and no hardware is touched, so this runs on a PC.
// Unsigned subtraction (now_ms - old_ms) stays correct across uint32_t wrap-around.
// The caller (comm_safety.c) holds a mutex around every call.
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define ARB_LINK_TIMEOUT_MS  200   // a link is considered down after this much silence
#define ARB_RESYNC_MS        500   // after this long without executing, accept any seq

typedef enum {
    LINK_WIFI  = 0,
    LINK_BLE   = 1,
    LINK_COUNT = 2,
    LINK_NONE  = 0xFF,
} link_id_t;

typedef struct {
    uint32_t rx_count[LINK_COUNT];      // valid frames received per link (duplicates included)
    uint32_t dup_count;                 // frames dropped as duplicate or stale

    uint8_t  seq_last;                  // seq of the last executed frame
    uint32_t exe_last;                  // time of the last executed frame
    bool     ever_exe;
    uint32_t receive_last[LINK_COUNT];  // time of the last frame per link
    bool     ever_receive[LINK_COUNT];
} arbiter_t;

void arbiter_init(arbiter_t *a);

// Call for every frame that passed the CRC check. Returns true if it should be executed.
bool arbiter_accept(arbiter_t *a, link_id_t link, uint8_t seq, uint32_t now_ms);

// Rule 5
bool arbiter_link_alive(const arbiter_t *a, link_id_t link, uint32_t now_ms);

// Rule 6
link_id_t arbiter_active_link(const arbiter_t *a, uint32_t now_ms);
