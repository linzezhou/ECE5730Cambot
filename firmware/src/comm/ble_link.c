// ble_link.c - see ble_link.h
#include <stdio.h>
#include <string.h>

#include "btstack.h"
#include "pico/cyw43_arch.h"
#include "pico/async_context.h"

#include "ble_link.h"
#include "car.h"            // generated from car.gatt at build time (pico_btstack_make_gatt_header)

#define RX_HANDLE   ATT_CHARACTERISTIC_6E400002_B5A3_F393_E0A9_E50E24DCCA9E_01_VALUE_HANDLE
#define TX_HANDLE   ATT_CHARACTERISTIC_6E400003_B5A3_F393_E0A9_E50E24DCCA9E_01_VALUE_HANDLE
#define TX_CCC      ATT_CHARACTERISTIC_6E400003_B5A3_F393_E0A9_E50E24DCCA9E_01_CLIENT_CONFIGURATION_HANDLE

#define TX_MAX 32

// Only touched while holding the async_context lock (BTstack callbacks already hold it).
static ble_rx_cb_t        rx_cb;
static hci_con_handle_t   con = HCI_CON_HANDLE_INVALID;
static int                notify_on;
static uint8_t            tx_buf[TX_MAX];
static uint16_t           tx_len;
static int                tx_pending;
static btstack_packet_callback_registration_t hci_cb_reg;

// ---------------- RSSI ----------------
// A BTstack timer fires every 20 ms; if connected it calls gap_read_rssi(con). The result
// comes back as GAP_EVENT_RSSI_MEASUREMENT in packet_handler and is stored below.
// All of this runs in BTstack context, so no extra locking is needed.
#define RSSI_PERIOD_MS 20     
#define CONN_INT_MIN    12
#define CONN_INT_MAX    24
#define CONN_TIMEOUT    600     // supervision timeout, units of 10 ms = 6 s (iOS accepts 6..18 s)

static btstack_timer_source_t rssi_timer;
static volatile int8_t   rssi_last;      // latest reading (dBm)
static volatile uint32_t rssi_t_ms;      // when it was read (ms)
static volatile bool     rssi_valid;     // connected and read at least once

static void rssi_timer_handler(btstack_timer_source_t *ts) {
    if (con != HCI_CON_HANDLE_INVALID) {
        gap_read_rssi(con);
    }
    btstack_run_loop_set_timer(ts, RSSI_PERIOD_MS);
    btstack_run_loop_add_timer(ts);
}

// Advertising data: flags + complete name "PicoCar" + 128-bit service UUID (little-endian)
static const uint8_t adv_data[] = {
    0x02, BLUETOOTH_DATA_TYPE_FLAGS, 0x06,
    0x08, BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME, 'P', 'i', 'c', 'o', 'C', 'a', 'r',
    0x11, BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS,
    0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E,
};

static void start_advertising(void) {
    bd_addr_t null_addr = {0};
    // advertising interval 100 ms (units of 0.625 ms)
    gap_advertisements_set_params(160, 160, 0, 0, null_addr, 0x07, 0x00);
    gap_advertisements_set_data(sizeof(adv_data), (uint8_t *)adv_data);
    gap_advertisements_enable(1);
}

static void packet_handler(uint8_t type, uint16_t channel, uint8_t *packet, uint16_t size) {
    (void)channel; (void)size;
    if (type != HCI_EVENT_PACKET) return;

    switch (hci_event_packet_get_type(packet)) {
    case BTSTACK_EVENT_STATE:
        if (btstack_event_state_get_state(packet) == HCI_STATE_WORKING) {
            start_advertising();
            printf("[ble] advertising as \"PicoCar\"\n");
            btstack_run_loop_set_timer_handler(&rssi_timer, rssi_timer_handler);
            btstack_run_loop_set_timer(&rssi_timer, RSSI_PERIOD_MS);
            btstack_run_loop_remove_timer(&rssi_timer);
            btstack_run_loop_add_timer(&rssi_timer);
        }
        break;

    case HCI_EVENT_LE_META:
        if (hci_event_le_meta_get_subevent_code(packet) == HCI_SUBEVENT_LE_CONNECTION_COMPLETE) {
            // [fix] the event also reports failed attempts: only a successful one is a connection
            uint8_t st = hci_subevent_le_connection_complete_get_status(packet);
            if (st != ERROR_CODE_SUCCESS) {
                printf("[ble] connection failed, status=0x%02x\n", st);
                break;
            }
            con = hci_subevent_le_connection_complete_get_connection_handle(packet);
            printf("[ble] connected, interval=%.2f ms\n",
                   hci_subevent_le_connection_complete_get_conn_interval(packet) * 1.25f);
            gap_request_connection_parameter_update(con, CONN_INT_MIN, CONN_INT_MAX, 0, CONN_TIMEOUT);  
        } else if (hci_event_le_meta_get_subevent_code(packet) == HCI_SUBEVENT_LE_CONNECTION_UPDATE_COMPLETE) {
            uint8_t st = hci_subevent_le_connection_update_complete_get_status(packet);   // [fix]
            if (st != ERROR_CODE_SUCCESS)
                printf("[ble] interval update failed, status=0x%02x\n", st);
            else
                printf("[ble] interval=%.2f ms\n",  
                       hci_subevent_le_connection_update_complete_get_conn_interval(packet) * 1.25f);
        }
        break;

    case HCI_EVENT_DISCONNECTION_COMPLETE:
        con = HCI_CON_HANDLE_INVALID;
        notify_on = 0;
        tx_pending = 0;
        printf("[ble] disconnected\n");   // BTstack resumes advertising by itself
        rssi_valid = false;
        break;

    case GAP_EVENT_RSSI_MEASUREMENT: {   // result of gap_read_rssi()
        // [fix] Only our current connection, and never 127 ("RSSI not available" in HCI):
        // through the distance model 127 dBm would mean "the phone is right here".
        if (gap_event_rssi_measurement_get_con_handle(packet) != con) break;
        int8_t r = (int8_t)gap_event_rssi_measurement_get_rssi(packet);
        if (r == 127) break;
        rssi_last  = r;
        rssi_t_ms  = btstack_run_loop_get_time_ms();
        rssi_valid = true;
        break;
    }

    case ATT_EVENT_CAN_SEND_NOW:
        if (tx_pending && notify_on && con != HCI_CON_HANDLE_INVALID)
            att_server_notify(con, TX_HANDLE, tx_buf, tx_len);
        tx_pending = 0;
        break;

    default:
        break;
    }
}

static uint16_t att_read_cb(hci_con_handle_t c, uint16_t handle, uint16_t offset,
                            uint8_t *buffer, uint16_t buffer_size) {
    (void)c;
    if (handle == TX_CCC) {                      // [fix] report the current subscription (2 bytes)
        uint16_t v = notify_on ? GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION : 0;
        return att_read_callback_handle_little_endian_16(v, offset, buffer, buffer_size);
    }
    return 0;
}

static int att_write_cb(hci_con_handle_t c, uint16_t handle, uint16_t mode,
                        uint16_t offset, uint8_t *buffer, uint16_t size) {
    // [fix] Only plain writes. A prepared ("long") write would hand us a command before the
    // client commits it; our frames are short, so refuse prepare / execute / cancel outright.
    if (mode != ATT_TRANSACTION_MODE_NONE) return ATT_ERROR_REQUEST_NOT_SUPPORTED;
    if (handle == TX_CCC) {                      // client turned notifications on/off
        // [fix] the CCC value is exactly 2 bytes at offset 0; report errors instead of "OK"
        if (offset != 0) return ATT_ERROR_INVALID_OFFSET;
        if (size != 2)   return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;
        notify_on = (little_endian_read_16(buffer, 0) ==
                     GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION);
        con = c;
        return 0;
    }
    if (handle == RX_HANDLE) {                   // command frame written
        if (rx_cb) rx_cb(buffer, size);
        return 0;
    }
    return 0;
}

void ble_link_init(ble_rx_cb_t on_rx) {
    async_context_t *ctx = cyw43_arch_async_context();
    async_context_acquire_lock_blocking(ctx);

    rx_cb = on_rx;
    l2cap_init();
    sm_init();
    att_server_init(profile_data, att_read_cb, att_write_cb);

    hci_cb_reg.callback = &packet_handler;
    hci_add_event_handler(&hci_cb_reg);
    att_server_register_packet_handler(packet_handler);

    hci_power_control(HCI_POWER_ON);

    async_context_release_lock(ctx);
}

void ble_link_send(const uint8_t *data, size_t len) {
    if (len > TX_MAX) return;
    async_context_t *ctx = cyw43_arch_async_context();
    async_context_acquire_lock_blocking(ctx);
    // [fix] One notification carries at most MTU - 3 bytes; longer would be cut off silently.
    if (notify_on && con != HCI_CON_HANDLE_INVALID && !tx_pending && len + 3 <= att_server_get_mtu(con)) {
        memcpy(tx_buf, data, len);
        tx_len = (uint16_t)len;
        tx_pending = 1;
        att_server_request_can_send_now_event(con);
    }
    async_context_release_lock(ctx);
}

bool ble_link_get_rssi(int8_t *rssi, uint32_t *t_ms) {
    async_context_t *ctx = cyw43_arch_async_context();
    async_context_acquire_lock_blocking(ctx);
    bool ok = rssi_valid;
    if (ok) {
        *rssi = rssi_last;
        *t_ms = rssi_t_ms;
    }
    async_context_release_lock(ctx);
    return ok;
}

int ble_link_connected(void) {
    return con != HCI_CON_HANDLE_INVALID;
}
