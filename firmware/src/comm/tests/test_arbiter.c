// test_arbiter.c - dual-link arbiter rules (runs on a PC; see tests/run_tests.py)
//
// A failing CHECK prints its line and condition; prints "all arbiter tests passed" on success.
#include <stdio.h>
#include "link_arbiter.h"

static int fails, total;
#define CHECK(c) do { total++; if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main(void) {
    arbiter_t a;
    uint32_t t = 1000;

    // ---------- rule 1: de-duplication ----------
    arbiter_init(&a);
    CHECK(arbiter_accept(&a, LINK_WIFI, 10, t) == true);         // the first frame is always accepted
    CHECK(arbiter_accept(&a, LINK_BLE,  10, t + 5) == false);    // same seq arriving late over BLE -> dropped
    CHECK(a.dup_count == 1);
    CHECK(a.rx_count[LINK_WIFI] == 1 && a.rx_count[LINK_BLE] == 1);   // rule 7: both counted

    // same when BLE arrives first and Wi-Fi second
    CHECK(arbiter_accept(&a, LINK_BLE,  11, t + 50) == true);
    CHECK(arbiter_accept(&a, LINK_WIFI, 11, t + 52) == false);
    CHECK(a.dup_count == 2);

    // ---------- rule 2: stale frames dropped ----------
    CHECK(arbiter_accept(&a, LINK_WIFI, 13, t + 100) == true);   // 12 was lost, 13 arrives: accepted
    CHECK(arbiter_accept(&a, LINK_BLE,  12, t + 101) == false);  // late 12 is older than 13 -> dropped
    CHECK(a.dup_count == 3);

    // ---------- rule 3: sequence wrap-around ----------
    arbiter_init(&a);
    t = 5000;
    CHECK(arbiter_accept(&a, LINK_WIFI, 254, t) == true);
    CHECK(arbiter_accept(&a, LINK_WIFI, 255, t + 50) == true);
    CHECK(arbiter_accept(&a, LINK_WIFI, 0,   t + 100) == true);   // 0 comes after 255, so it is newer
    CHECK(arbiter_accept(&a, LINK_BLE,  255, t + 105) == false);  // late 255 is older
    CHECK(arbiter_accept(&a, LINK_WIFI, 1,   t + 150) == true);

    // ---------- rule 4: resync after a long gap ----------
    arbiter_init(&a);
    t = 10000;
    CHECK(arbiter_accept(&a, LINK_WIFI, 200, t) == true);
    CHECK(arbiter_accept(&a, LINK_WIFI, 150, t + 50) == false);   // normally 150 is "older" than 200
    CHECK(arbiter_accept(&a, LINK_WIFI, 150, t + 50 + ARB_RESYNC_MS + 1) == true);  // nothing executed for a while -> resync
    CHECK(arbiter_accept(&a, LINK_WIFI, 151, t + 50 + ARB_RESYNC_MS + 51) == true);

    // ---------- rule 5: link alive ----------
    arbiter_init(&a);
    t = 20000;
    CHECK(arbiter_link_alive(&a, LINK_WIFI, t) == false);         // never received
    CHECK(arbiter_link_alive(&a, LINK_BLE,  t) == false);
    arbiter_accept(&a, LINK_WIFI, 1, t);
    arbiter_accept(&a, LINK_BLE,  1, t + 3);                      // a duplicate also proves the link is alive
    CHECK(arbiter_link_alive(&a, LINK_WIFI, t + 100) == true);
    CHECK(arbiter_link_alive(&a, LINK_BLE,  t + 100) == true);
    CHECK(arbiter_link_alive(&a, LINK_WIFI, t + ARB_LINK_TIMEOUT_MS + 1) == false);

    // ---------- rule 6: active link ----------
    arbiter_init(&a);
    t = 30000;
    CHECK(arbiter_active_link(&a, t) == LINK_NONE);
    arbiter_accept(&a, LINK_BLE, 1, t);
    CHECK(arbiter_active_link(&a, t + 10) == LINK_BLE);           // only BLE
    arbiter_accept(&a, LINK_WIFI, 2, t + 50);
    arbiter_accept(&a, LINK_BLE,  2, t + 52);
    CHECK(arbiter_active_link(&a, t + 60) == LINK_WIFI);          // both alive -> Wi-Fi preferred
    // Wi-Fi drops, only BLE keeps sending
    for (int i = 0; i < 6; i++) arbiter_accept(&a, LINK_BLE, (uint8_t)(3 + i), t + 100 + 50 * i);
    CHECK(arbiter_active_link(&a, t + 360) == LINK_BLE);          // falls back to BLE
    CHECK(arbiter_active_link(&a, t + 360 + ARB_LINK_TIMEOUT_MS + 1) == LINK_NONE);

    // ---------- end to end: app sends on both, Wi-Fi drops midway ----------
    arbiter_init(&a);
    t = 40000;
    int executed = 0;
    for (int i = 0; i < 40; i++) {                                // 2 s at 20 Hz
        uint8_t seq = (uint8_t)(250 + i);                         // wraps around midway
        uint32_t now = t + 50 * i;
        if (i < 20)  executed += arbiter_accept(&a, LINK_WIFI, seq, now);       // Wi-Fi for the first second
        executed += arbiter_accept(&a, LINK_BLE, seq, now + 4);                 // BLE all the time
    }
    CHECK(executed == 40);                                        // every seq executed exactly once
    CHECK(a.dup_count == 20);
    CHECK(a.rx_count[LINK_WIFI] == 20 && a.rx_count[LINK_BLE] == 40);

    printf("%d / %d checks passed\n", total - fails, total);
    if (!fails) printf("all arbiter tests passed\n");
    return fails != 0;
}
