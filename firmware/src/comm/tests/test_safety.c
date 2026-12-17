// test_safety.c - protocol encode/decode and the safety state machine (runs on a PC)
#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "protocol.h"
#include "safety_logic.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main(void) {
    // ---- protocol ----
    CHECK(proto_crc16((const uint8_t *)"123456789", 9) == 0x29B1);   // standard CRC-16/CCITT-FALSE check value
    proto_frame_t f = { .seq = 7, .type = MSG_CMD_VEL, .len = 4, .payload = {0x2C, 0x01, 0x18, 0xFC} };
    uint8_t buf[PROTO_MAX_FRAME];
    size_t n = proto_encode(&f, buf, sizeof buf);
    printf("frame:"); for (size_t i = 0; i < n; i++) printf(" %02X", buf[i]); printf("\n");
    proto_frame_t g;
    CHECK(proto_decode(buf, n, &g) && g.seq == 7 && rd_i16(&g.payload[0]) == 300 && rd_i16(&g.payload[2]) == -1000);
    buf[6] ^= 1; CHECK(!proto_decode(buf, n, &g));                   // corrupted frame must fail the CRC

    // ---- safety (thresholds from safety_logic.h: 100 mm trigger, 180 mm clear,
    //      3 confirmations, slow zone 500 -> 100 mm, dropout tolerance) ----
    safety_t s; float v, w; uint32_t t = 1000;
#define STEP(cv, cw, ok, mm) do { t += 20; safety_on_cmd(&s, cv, cw, t); safety_step(&s, t, ok, mm, &v, &w); } while (0)
#define NEAR(a, b) (fabsf((a) - (b)) < 1e-4f)
    safety_init(&s);
    safety_step(&s, t, false, 0, &v, &w);
    CHECK(s.state == SAFE_TIMEOUT && v == 0);                        // no command since boot -> stopped

    STEP(0.4f, 0, true, 1000); CHECK(s.state == SAFE_NORMAL && NEAR(v, 0.4f));   // far: full speed
    STEP(0.4f, 0, true, 500);  CHECK(NEAR(v, 0.4f));                 // slow zone starts at 500 mm
    STEP(0.4f, 0, true, 300);  CHECK(NEAR(v, 0.2f));                 // half way: half speed
    STEP(-0.2f, 0, true, 150); CHECK(NEAR(v, -0.2f));                // reversing is never slowed

    STEP(0.4f, 0, true, 80);   CHECK(s.state == SAFE_NORMAL && v == 0);   // 1st near reading: not yet
    STEP(0.4f, 0, true, 80);   CHECK(s.state == SAFE_NORMAL);              // 2nd
    STEP(0.4f, 0, true, 80);   CHECK(s.state == SAFE_BACKING && v < 0);    // 3rd: auto-reverse

    // [fix] STOP during the auto-reverse ends it at once
    t += 20; safety_on_cmd(&s, 0, 0, t); safety_stop(&s); safety_step(&s, t, true, 80, &v, &w);
    CHECK(s.state == SAFE_HOLD && v == 0 && w == 0);

    // a fresh obstacle encounter: let the reverse run out
    safety_init(&s);
    STEP(0.4f, 0, true, 80); STEP(0.4f, 0, true, 80); STEP(0.4f, 0, true, 80);
    CHECK(s.state == SAFE_BACKING);
    for (int i = 0; i < 30; i++) STEP(0.4f, 0, true, 150);
    CHECK(s.state == SAFE_HOLD && v == 0);                           // 150 mm: between thresholds -> hold
    STEP(0, 1.0f, true, 150);  CHECK(s.state == SAFE_HOLD && NEAR(w, 1.0f));   // may turn away
    STEP(-0.1f, 0, true, 150); CHECK(NEAR(v, -0.1f));                // may back away
    STEP(0.4f, 0, false, 0);   CHECK(s.state == SAFE_HOLD && v == 0);       // one dropout keeps the obstacle
    for (int i = 0; i < SAFE_MISS_COUNT + 1; i++) STEP(0.4f, 0, false, 0);
    CHECK(s.state == SAFE_NORMAL);                                   // a long dropout clears it
    STEP(0.4f, 0, true, 200);  CHECK(s.state == SAFE_NORMAL);        // 200 > 180: clear stays clear

    t += 300; safety_step(&s, t, true, 1000, &v, &w);
    CHECK(s.state == SAFE_TIMEOUT && v == 0 && w == 0);              // 300 ms without a command -> stop

    printf(fails ? "SOME FAILED\n" : "ALL PASSED\n");
    return fails ? 1 : 0;
}
