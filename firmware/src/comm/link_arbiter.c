#include <string.h>
#include "link_arbiter.h"

void arbiter_init(arbiter_t *a){
    memset(a, 0, sizeof *a);
}

bool arbiter_accept (arbiter_t *a, link_id_t link, uint8_t seq, uint32_t now_ms){
    if (link >= LINK_COUNT) return false;

    a ->rx_count[link]++;
    a ->receive_last[link] = now_ms;
    a ->ever_receive[link] = true;

    bool first = ! a -> ever_exe;
    bool resync = (now_ms - a->exe_last) > ARB_RESYNC_MS;
    bool newer = (int8_t)(uint8_t)(seq - a->seq_last)> 0;

    if(first | resync | newer) {
        a-> ever_exe = true;
        a-> exe_last = now_ms;
        a-> seq_last = seq;
        return true;
    }

    a->dup_count ++;
    return false;
}

bool arbiter_link_alive(const arbiter_t *a, link_id_t link, uint32_t now_ms){
    if (link >= LINK_COUNT) return false;
    if (!a -> ever_receive[link] || (now_ms - a->receive_last[link] > ARB_LINK_TIMEOUT_MS))return false;
    return true;
}

link_id_t arbiter_active_link(const arbiter_t *a, uint32_t now_ms){
    bool wifi_up = arbiter_link_alive(a, LINK_WIFI, now_ms);
    bool ble_up = arbiter_link_alive(a, LINK_BLE, now_ms);

    if(wifi_up) return LINK_WIFI;
    else if (ble_up) return LINK_BLE;
    else return LINK_NONE;
}